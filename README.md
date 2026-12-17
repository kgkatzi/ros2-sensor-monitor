# ROS 2 Sensor Monitor & Safety Supervisor

![CI](https://github.com/kgkatzi/ros2-sensor-monitor/actions/workflows/ci.yml/badge.svg)

A ROS 2 Humble (C++17) project modelling the **safety layer of a robot**: a simulated sensor, a monitor, and a supervisor that throttles or stops velocity commands when measurements become unsafe.

Fully containerised with Docker, unit-tested with GoogleTest, and automatically built and tested using GitHub Actions.


## Architecture

```mermaid
flowchart LR
  S[sensor_node] -- "/temperature<br/>Measurement" --> M[monitor_node]
  S -- "/temperature" --> V[supervisor_node]
  B[robot brain / teleop] -- "/cmd_vel_raw<br/>Twist" --> V
  V -- "/cmd_vel<br/>Twist" --> R[motors]
  V -- "/safety_state<br/>SafetyState (latched)" --> U[UI / logger]
  O[operator] -- "service /reset_fault" --> V
```

### Nodes

| Node | Role |
|------|------|
| `sensor_node` | Simulated sensor publishing temperature measurements. Sampling rate, base value, amplitude and noise are configurable through ROS parameters. |
| `monitor_node` | Monitors incoming measurements and reports threshold violations. |
| `supervisor_node` | Implements the safety state machine and filters velocity commands according to the current safety state. |

### Safety States

The supervisor implements three states:

- **OK:** Velocity commands pass through unchanged.
- **WARNING:** Linear and angular velocities are scaled down.
- **FAULT:** Velocity commands are replaced with zero velocity.

The state transitions are:

`OK → WARNING → FAULT`

A FAULT state remains active until an operator explicitly requests a reset.

## Design Decisions

- **Independent safety logic:** The core safety state machine is implemented in plain C++ (`safety_logic.hpp`), independently of ROS 2. This makes the logic easier to test and maintain.
- **Debouncing:** FAULT requires a configurable number of consecutive over-threshold measurements, preventing a single noisy reading from triggering a fault.
- **Latched fault:** Once triggered, FAULT cannot be cleared automatically. An operator must call the `/reset_fault` service, and the latest measurement must be safe.
- **Velocity safety gate:** The supervisor filters incoming `Twist` commands before forwarding them to `/cmd_vel`.
- **QoS:** `/safety_state` uses reliable, transient-local QoS so late subscribers can receive the latest published safety state.
- **Custom interfaces:** Messages and services are defined in a separate package, `sensor_monitor_interfaces`.

## Technologies

- C++17
- ROS 2 Humble
- rclcpp
- ROS 2 custom messages and services
- GoogleTest
- CMake / colcon
- Docker
- GitHub Actions

## Project Structure

```text
ros2-sensor-monitor/
├── .github/
│   └── workflows/
│       └── ci.yml
├── docs/
│   └── demo.gif
├── src/
│   ├── sensor_monitor/
│   │   ├── config/
│   │   ├── include/
│   │   │   └── sensor_monitor/
│   │   │       └── safety_logic.hpp
│   │   ├── launch/
│   │   ├── src/
│   │   ├── test/
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── sensor_monitor_interfaces/
├── Dockerfile
└── README.md
```

## Docker Setup

Build the Docker image:

```bash
docker build -t ros2-sensor-monitor:humble .
```

Start the development container:

```bash
docker run -it --name sensor_monitor_dev \
  -v "$(pwd)":/ws \
  ros2-sensor-monitor:humble
```

If the container already exists:

```bash
docker start -ai sensor_monitor_dev
```

## Build

Inside the container:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

## Run

Launch all three nodes:

```bash
ros2 launch sensor_monitor sensor_monitor.launch.py
```

The launch file starts:

- `sensor_node`
- `monitor_node`
- `supervisor_node`

All nodes load their parameters from the shared YAML configuration.

## Usage Examples

### Inspect Topics

```bash
ros2 topic list
ros2 topic echo /temperature
ros2 topic echo /safety_state --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /cmd_vel
```

### Publish a Velocity Command

```bash
ros2 topic pub -r 5 /cmd_vel_raw geometry_msgs/msg/Twist \
"{linear: {x: 1.0}, angular: {z: 0.4}}"
```

### Change Sensor Parameters

```bash
ros2 param set /sensor_node base_value 40.0
ros2 param set /sensor_node amplitude 0.0
```

### Reset a Latched Fault

```bash
ros2 service call /reset_fault sensor_monitor_interfaces/srv/ResetFault "{}"
```

The reset succeeds only when the latest measurement is within the safe range.

### Inspect the System

```bash
ros2 param list /sensor_node
ros2 param get /supervisor_node fault_threshold
ros2 service list
ros2 topic info /safety_state -v
ros2 node info /supervisor_node
```

## Tests

Run the unit tests:

```bash
colcon test --packages-select sensor_monitor
colcon test-result --verbose
```

The `SafetyLogic` class is tested independently using GoogleTest.

The tests cover:

- Initial state.
- WARNING transitions and recovery.
- Consecutive samples required for FAULT.
- Latched FAULT behavior.
- Safe fault reset.
- Rejection of invalid reset requests.

## Continuous Integration

GitHub Actions automatically builds the Docker image, compiles the ROS 2 workspace and runs the tests on every push to `main` and pull request.

## Known Limitations & Future Work

- No watchdog for missing sensor data yet.
- No support for multiple sensors.
- Lifecycle node integration.
- ROS 2 diagnostics.
- Gazebo simulation and Nav2 integration in a future phase.

## License

Apache-2.0