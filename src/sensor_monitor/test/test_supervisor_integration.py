import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_monitor_interfaces.msg import Measurement, SafetyState
from sensor_monitor_interfaces.srv import ResetFault


def generate_test_description():
    supervisor = launch_ros.actions.Node(
        package='sensor_monitor',
        executable='supervisor_node',
        name='supervisor_node',
        parameters=[{
            'warn_threshold': 30.0,
            'fault_threshold': 35.0,
            'fault_count': 2,
            'hysteresis': 1.0,
            'warning_speed_scale': 0.5,
            'cmd_timeout_s': 0.5,
            'sensor_timeout_s': 1.0,
        }],
        output='screen',
    )
    return launch.LaunchDescription([supervisor, launch_testing.actions.ReadyToTest()])


class TestSupervisor(unittest.TestCase):


    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('supervisor_test')
        cls.last_cmd = None
        cls.cmd_log = []
        cls.state = None
        cls.reason = ''

        cls.measurement_pub = cls.node.create_publisher(Measurement, 'temperature', 10)
        cls.cmd_pub = cls.node.create_publisher(Twist, 'cmd_vel_raw', 10)
        cls.reset_client = cls.node.create_client(ResetFault, 'reset_fault')

        def on_cmd(msg):
            cls.last_cmd = msg
            cls.cmd_log.append(msg.linear.x)

        def on_state(msg):
            cls.state = msg.state
            cls.reason = msg.reason

        cls.node.create_subscription(Twist, 'cmd_vel_safe', on_cmd, 10)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(SafetyState, 'safety_state', on_state, latched)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()



    def _publish_measurement(self, value):
        msg = Measurement()
        msg.sensor_id = 'test_sensor'
        msg.value = float(value)
        msg.unit = 'C'
        self.measurement_pub.publish(msg)

    def _publish_cmd(self, linear_x):
        msg = Twist()
        msg.linear.x = float(linear_x)
        self.cmd_pub.publish(msg)

    def cmd_is(self, linear_x):
        return self.last_cmd is not None and abs(self.last_cmd.linear.x - linear_x) < 1e-6

    def drive(self, value=None, cmd_x=None, until=None, duration=None, timeout=5.0):


        end = time.monotonic() + (duration if duration is not None else timeout)
        while time.monotonic() < end:
            if value is not None:
                self._publish_measurement(value)
            if cmd_x is not None:
                self._publish_cmd(cmd_x)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if until is not None and until():
                return True
        return until is None

    def call_reset(self):
        self.assertTrue(self.reset_client.wait_for_service(timeout_sec=5.0))
        future = self.reset_client.call_async(ResetFault.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertTrue(future.done(), 'reset_fault did not answer')
        return future.result()



    def test_1_ok_passes_command(self):
        self.assertTrue(self.drive(value=25.0, cmd_x=1.0, until=lambda: self.cmd_is(1.0)))

    def test_2_warning_halves_speed(self):
        self.assertTrue(self.drive(value=32.0, cmd_x=1.0, until=lambda: self.cmd_is(0.5)))

    def test_3_fault_stops_robot_and_is_latched(self):
        self.assertTrue(self.drive(
            value=40.0, cmd_x=1.0,
            until=lambda: self.state == SafetyState.FAULT and self.cmd_is(0.0)))


        self.drive(value=20.0, cmd_x=1.0, duration=0.5)
        self.cmd_log.clear()
        self.drive(value=20.0, cmd_x=1.0, duration=1.0)
        self.assertGreater(len(self.cmd_log), 5)
        self.assertTrue(all(abs(x) < 1e-6 for x in self.cmd_log))
        self.assertEqual(self.state, SafetyState.FAULT)

    def test_4_reset_restores_motion(self):
        self.drive(value=20.0, cmd_x=1.0, duration=0.5)
        response = self.call_reset()
        self.assertTrue(response.success, response.message)
        self.assertTrue(self.drive(
            value=20.0, cmd_x=1.0,
            until=lambda: self.cmd_is(1.0) and self.state == SafetyState.OK))

    def test_5_sensor_timeout_causes_fault(self):

        self.assertTrue(self.drive(
            cmd_x=1.0, timeout=6.0,
            until=lambda: (self.state == SafetyState.FAULT and 'timeout' in self.reason and
                           self.cmd_is(0.0))))

    def test_6_reset_requires_fresh_sensor_data(self):
        response = self.call_reset()
        self.assertFalse(response.success)
        self.assertIn('stale', response.message)

        self.drive(value=20.0, duration=0.5)
        response = self.call_reset()
        self.assertTrue(response.success, response.message)

    def test_7_command_timeout_stops_robot(self):
        self.assertTrue(self.drive(value=20.0, cmd_x=1.0, until=lambda: self.cmd_is(1.0)))

        self.assertTrue(self.drive(value=20.0, until=lambda: self.cmd_is(0.0), timeout=3.0))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)