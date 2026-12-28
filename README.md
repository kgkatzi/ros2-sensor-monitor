# ROS 2 Sensor Monitor & Safety Supervisor

[![CI](https://github.com/kgkatzi/ros2-sensor-monitor/actions/workflows/ci.yml/badge.svg)](https://github.com/kgkatzi/ros2-sensor-monitor/actions/workflows/ci.yml)

A ROS 2 Humble (C++17) project implementing a **robot safety monitoring and supervision system**, integrated with a simulated differential-drive robot in Gazebo Fortress.

The project combines thermal monitoring, safety supervision, autonomous navigation, LiDAR-based obstacle avoidance, and camera-based visual perception.

The system estimates motor temperature from the robot's actual motion, monitors safety thresholds, and supervises velocity commands. It automatically reduces robot speed in `WARNING`, stops the robot in `FAULT`, and prevents uncontrolled motion when incoming velocity commands time out.

The robot can autonomously navigate using Nav2 and LiDAR, detect a visual target using an RGB camera, and approach it through a visual servoing controller. All velocity commands pass through the safety supervision layer.

The project is fully containerised with Docker, uses ROS 2 custom interfaces, and includes independently unit-tested C++ components.

![Safety supervisor simulation](docs/demo-sim.gif)

![Autonomous navigation demo](docs/demo-navigation.gif)

![Visual perception and servoing demo](docs/demo-perception.gif)

---

## Architecture

### Simulation and Safety Supervision

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Fortress (arena.sdf)"]
    R["Differential-drive robot<br/>URDF / xacro"]
  end

  R -- "/odom, /tf, /joint_states, /clock" --> B["ros_gz_bridge"]
  B -- "/cmd_vel_safe" --> R
  B -- "/odom" --> T["thermal_node"]
  T -- "/temperature<br/>Measurement" --> V["supervisor_node"]
  T -- "/temperature" --> M["monitor_node"]
  C["Teleop / external controller"] -- "/cmd_vel_raw" --> V
  V -- "/cmd_vel_safe" --> B
  V -- "/safety_state (latched)" --> U["UI / logger"]
  O["Operator"] -- "/reset_fault service" --> V
```

The thermal model estimates motor temperature based on the robot's actual linear and angular velocity, obtained from `/odom`.

The `thermal_node` publishes temperature measurements. Both the `monitor_node` and `supervisor_node` receive these measurements.

The supervisor acts as a safety gate between motion controllers and the robot:

- In `OK`, velocity commands pass through unchanged.
- In `WARNING`, linear and angular velocities are scaled down.
- In `FAULT`, the robot receives zero velocity.
- If incoming commands stop arriving, the command timeout triggers a zero-velocity command.

### Autonomous Navigation

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Fortress (arena.sdf)"]
    R["Robot + GPU LiDAR"]
  end

  R -- "/scan, /odom, /tf, /clock" --> B["ros_gz_bridge"]
  B -- "/scan" --> N["Nav2 + AMCL"]
  M[("Map: arena.yaml")] --> N
  N -- "/cmd_vel" --> V["supervisor_node"]
  P["patrol_node"] -- "NavigateToPose action" --> N
  B -- "/odom" --> T["thermal_node"]
  T -- "/temperature" --> V
  V -- "/cmd_vel_safe" --> B
  V -- "/safety_state (latched)" --> U["UI / logger"]
  O["Operator"] -- "/reset_fault service" --> V
```

The navigation stack uses LiDAR data and a saved map to plan and execute autonomous movement.

- **SLAM Toolbox** builds the map.
- **AMCL** provides robot localisation using the saved map.
- **Nav2** handles path planning and autonomous navigation.
- **patrol_node** sends navigation goals through the `NavigateToPose` action interface.

Nav2 does not directly control the motors. Its velocity commands pass through the safety supervisor before reaching Gazebo.

The supervisor remains independent of Nav2 and applies the same safety rules during autonomous navigation.

### Visual Perception and Servoing

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Fortress"]
    R["Robot + RGB Camera"]
  end

  R -- "/camera/image_raw" --> VN["vision_node<br/>OpenCV HSV"]
  VN -- "/detection<br/>Detection" --> VS["visual_servo_node"]
  VN -- "/camera/debug_image" --> UI["image_view"]
  VS -- "/cmd_vel_raw" --> S["supervisor_node"]
  T["thermal_node"] -- "/temperature" --> S
  S -- "/cmd_vel_safe" --> R
```

The camera provides RGB images to `vision_node`, which uses OpenCV to detect a blue target based on HSV colour thresholding.

The detection result includes:

- Whether the target is detected.
- Its horizontal bearing relative to the camera.
- Its image area ratio.
- Its image centre coordinates.

The `visual_servo_node` uses these measurements to control robot motion through a state machine:

1. `SEARCH`: Rotate until the target is detected.
2. `ALIGN`: Rotate to centre the target in the camera image.
3. `APPROACH`: Move towards the target while correcting the heading.
4. `REACHED`: Stop when the target covers the configured percentage of the image.

A red distractor is ignored by the colour detector.

The visual servo controller publishes velocity commands to `/cmd_vel_raw`. These commands pass through the same safety supervision layer before reaching the robot.

---

## Nodes

| Node | Role |
|---|---|
| `thermal_node` | Estimates motor temperature using a first-order thermal model and robot odometry. Publishes `Measurement` messages. |
| `monitor_node` | Monitors temperature measurements and evaluates safety thresholds. |
| `supervisor_node` | Implements the safety state machine, filters velocity commands, publishes safety state and handles fault reset requests. |
| `patrol_node` | Sends autonomous navigation goals to Nav2 using the `NavigateToPose` action interface. |
| `vision_node` | Processes camera images using OpenCV and publishes target detection results and debug images. |
| `visual_servo_node` | Implements the visual servo state machine and publishes velocity commands for autonomous target approach. |

---

## Safety States

The supervisor implements three states:

- **OK:** Velocity commands pass through unchanged.
- **WARNING:** Linear and angular velocities are scaled down.
- **FAULT:** Velocity commands are replaced with zero velocity.

The main state transitions are:

`OK → WARNING → FAULT`

A FAULT state remains active until an operator explicitly requests a reset. The reset is accepted only when the latest measurement is within the safe range.

The supervisor also implements a command watchdog. If no new velocity command arrives within the configured timeout, it publishes a zero-velocity command.

---

## Design Decisions

### Core Safety and Thermal Logic

- **Independent C++ models:** `ThermalModel` and `SafetyLogic` are implemented in plain C++, independently of ROS 2. This allows their logic to be unit-tested without running a ROS system or simulation.
- **Thermal model:** Motor temperature is estimated using a first-order differential equation, with heating proportional to motor load and cooling proportional to the difference between motor and ambient temperature.
- **Debouncing:** FAULT requires a configurable number of consecutive over-threshold measurements, preventing a single noisy reading from triggering a fault.
- **Latched fault:** Once triggered, FAULT cannot be cleared automatically. An operator must call the `/reset_fault` service, and the latest measurement must be safe.
- **Velocity safety gate:** The supervisor filters incoming `Twist` commands before forwarding them to `/cmd_vel_safe`.
- **Command timeout:** The supervisor republishes the last accepted command at 20 Hz and sends zero velocity when commands stop arriving.
- **QoS:** `/safety_state` uses reliable, transient-local QoS so late subscribers can receive the latest published safety state.
- **Custom interfaces:** Messages and services are defined in a separate package, `sensor_monitor_interfaces`.
- **Simulation:** Gazebo Fortress and its DiffDrive plugin simulate robot motion, while `ros_gz_bridge` connects Gazebo Transport and ROS 2 topics.
- **TF tree:** The robot uses the hierarchy `odom → base_link → {wheels, casters, lidar_link, camera_link}`. Gazebo provides odometry, while `robot_state_publisher` publishes the robot link transforms using joint states.
- **Simulation time:** Simulation nodes use `use_sim_time` and follow the `/clock` topic.

### Phase 4: Autonomous Navigation

- **Safety gate by topic design:** The supervisor is the only publisher of `/cmd_vel_safe`, the only command topic bridged into Gazebo.
- **Nav2 integration:** Nav2 publishes velocity commands through a launch remapping to the supervisor input.
- **Asynchronous patrol:** `patrol_node` uses an asynchronous action client rather than blocking calls and retries failed waypoints.
- **Mapping and localisation:** SLAM Toolbox is used to build the map, while AMCL performs localisation on the saved map.
- **Known limitation:** There is currently no hysteresis between `OK` and `WARNING`, so the state may fluctuate near the threshold.

### Phase 5: Visual Perception and Servoing

- **Separation of concerns:** `ColorDetector` and `ServoLogic` are plain C++ classes, independent of ROS, and tested with GoogleTest.
- **Synthetic image testing:** The detector is tested using generated images, without requiring Gazebo.
- **HSV thresholding:** Colour detection uses HSV rather than BGR, making it less sensitive to brightness variations.
- **Camera geometry:** Bearing is calculated using the camera's horizontal FOV, which must match the URDF configuration.
- **Servo state machine:** SEARCH, ALIGN, APPROACH, and REACHED states control the robot's behaviour.
- **Hysteresis:** The REACHED state uses separate entry and exit thresholds to prevent rapid switching around the stopping point.
- **Dropout handling:** Short periods without detection are tolerated before returning to SEARCH.
- **Safety integration:** Visual servo commands pass through the safety supervisor. If perception stops publishing commands, the supervisor's command timeout provides a fail-safe stop.
- **Simple image interface:** Standard `sensor_msgs/Image` topics are used without `image_transport`.

---


## Production features (phase 6)

```mermaid
stateDiagram-v2
  [*] --> Unconfigured
  Unconfigured --> Inactive: configure
  Inactive --> Active: activate
  Active --> Inactive: deactivate
  Inactive --> Unconfigured: cleanup
```

- **Lifecycle**: `thermal_node` is a managed node. It publishes only when `Active`; an invalid
  config makes `configure` fail instead of crashing the process.
- **Components**: `thermal_node`, `monitor_node` and `supervisor_node` are composable nodes.
  The same code runs as three processes or inside one container:
  `ros2 launch sensor_monitor_sim safety_demo.launch.py compose:=true`
- **Diagnostics**: the supervisor publishes `/diagnostics` (OK / WARN / ERROR).
- **Sensor watchdog**: if `/temperature` stops for `sensor_timeout_s`, the supervisor goes to FAULT,
  and the reset is refused until fresh data arrives.
- **Hysteresis** between WARNING and OK removes state chatter near the threshold.
- **rosbag2**: record a scenario and replay it without the simulator
  (`ros2 bag play bags/overheat --topics /temperature /cmd_vel_raw`) to tune the supervisor.
- **Tests**: 14 gtest unit tests (+ perception), and a `launch_testing` integration test that
  starts the real supervisor and checks gating, latching, reset, sensor and command timeouts.

## Known limitations

- The sensor watchdog arms on the first measurement; a sensor that never publishes is only
  reported as a WARN in diagnostics.
- `rqt_image_view` can show corrupted images with software/mixed GPU rendering; use `image_view`.
- Single-threaded executors: a long callback in one component delays the others in the same container.

## Technologies

- C++17
- ROS 2 Humble
- rclcpp
- ROS 2 custom messages and services
- OpenCV
- cv_bridge
- Gazebo Fortress
- URDF / xacro / SDF
- ros_gz_sim and ros_gz_bridge
- Nav2
- SLAM Toolbox
- AMCL
- LiDAR
- RGB Camera
- tf2
- GoogleTest
- CMake / colcon
- Docker
- GitHub Actions

---

## Project Structure

```text
ros2-sensor-monitor/
├── .github/
│   └── workflows/
│       └── ci.yml
├── docker/
│   └── run.sh
├── docs/
│   ├── demo-sim.gif
│   ├── demo-navigation.gif
│   └── demo-perception.gif
├── src/
│   ├── sensor_monitor/
│   │   ├── config/
│   │   ├── include/
│   │   │   └── sensor_monitor/
│   │   │       ├── safety_logic.hpp
│   │   │       └── thermal_model.hpp
│   │   ├── launch/
│   │   ├── src/
│   │   ├── test/
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── sensor_monitor_interfaces/
│   │   ├── msg/
│   │   ├── srv/
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   ├── sensor_monitor_perception/
│   │   ├── include/
│   │   │   └── sensor_monitor_perception/
│   │   │       ├── color_detector.hpp
│   │   │       └── servo_logic.hpp
│   │   ├── src/
│   │   ├── test/
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   └── sensor_monitor_sim/
│       ├── config/
│       ├── launch/
│       ├── maps/
│       ├── urdf/
│       ├── worlds/
│       ├── CMakeLists.txt
│       └── package.xml
├── Dockerfile
└── README.md
```

---

## Docker Setup

The project uses Docker to provide a reproducible ROS 2 Humble development environment with the required simulation dependencies.

On a Linux host, start the development container:

```bash
./docker/run.sh
```

Alternatively, build the image manually:

```bash
docker build -t ros2-sensor-monitor:humble \
  --build-arg UID=$(id -u) \
  --build-arg GID=$(id -g) .
```

Then start the container:

```bash
docker run -it --rm \
  --name sensor_monitor_dev \
  -v "$(pwd)":/ws \
  ros2-sensor-monitor:humble
```

The project directory is mounted into `/ws`, so changes made inside the container persist on the host.

The development script also configures the required display and device permissions for graphical simulation tools.

---

## Build

Inside the container:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

---

## Run the Simulation

### Phase 3: Safety Demonstration

Launch the safety demonstration:

```bash
ros2 launch sensor_monitor_sim safety_demo.launch.py
```

To run Gazebo in headless mode:

```bash
ros2 launch sensor_monitor_sim safety_demo.launch.py headless:=true
```

The launch file starts Gazebo Fortress, the simulated robot, `ros_gz_bridge`, `thermal_node`, `monitor_node`, and `supervisor_node`.

### Phase 4: Autonomous Navigation

Launch the autonomous navigation stack with Gazebo and RViz:

```bash
ros2 launch sensor_monitor_sim nav.launch.py rviz:=true
```

To enable autonomous patrol:

```bash
ros2 launch sensor_monitor_sim nav.launch.py patrol:=true rviz:=true
```

The navigation launch starts the simulated robot with LiDAR, the ROS-Gazebo bridges, Nav2, AMCL, the safety supervisor, and the thermal monitoring components.

The robot uses the saved map at `maps/arena.yaml` for localisation and navigation.

### Phase 4: Mapping with SLAM Toolbox

Start the SLAM launch:

```bash
ros2 launch sensor_monitor_sim slam.launch.py rviz:=true
```

Drive the robot using keyboard teleoperation:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_raw
```

Save the generated map:

```bash
ros2 run nav2_map_server map_saver_cli -f src/sensor_monitor_sim/maps/arena
```

### Phase 5: Visual Perception and Servoing

Launch the complete perception demo:

```bash
ros2 launch sensor_monitor_sim perception_demo.launch.py
```

The robot autonomously searches for the blue cube, aligns with it, approaches it, and stops when the target reaches the configured image-area threshold.

To run detection without autonomous movement:

```bash
ros2 launch sensor_monitor_sim perception_demo.launch.py servo:=false
```

In detection-only mode, the camera and detector remain active, but the visual servo controller is disabled.

#### View Camera Images

Display the raw camera image:

```bash
ros2 run image_view image_view --ros-args -r image:=/camera/image_raw
```

Display the processed image with the detection overlay:

```bash
ros2 run image_view image_view --ros-args -r image:=/camera/debug_image
```

#### Inspect Detection Results

```bash
ros2 topic echo /detection
```

To inspect only the detection status:

```bash
ros2 topic echo /detection --field detected
```

To inspect the target bearing:

```bash
ros2 topic echo /detection --field bearing
```

To inspect the target image area:

```bash
ros2 topic echo /detection --field area_ratio
```

---

## Usage Examples

### Publish Velocity Commands

Simulate an external controller sending velocity commands:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist \
"{linear: {x: 0.5}, angular: {z: 0.5}}"
```

The supervisor receives these commands, applies the current safety rules, and forwards the filtered commands to `/cmd_vel_safe`.

Stop the publisher with `Ctrl+C`.

### Inspect Temperature

```bash
ros2 topic echo /temperature --field value
```

### Inspect Safety State

```bash
ros2 topic echo /safety_state \
  --qos-durability transient_local \
  --qos-reliability reliable
```

### Reset a Latched Fault

If the supervisor enters `FAULT`, an operator can request a reset:

```bash
ros2 service call /reset_fault \
  sensor_monitor_interfaces/srv/ResetFault "{}"
```

The reset is accepted only when the latest temperature measurement is within the safe range.

### Inspect Robot Odometry

```bash
ros2 topic echo /odom
ros2 topic hz /odom
```

### Inspect LiDAR Data

```bash
ros2 topic echo /scan
ros2 topic hz /scan
```

### Inspect Velocity Topics

```bash
ros2 topic info /cmd_vel
ros2 topic info /cmd_vel_raw
ros2 topic info /cmd_vel_safe
```

### Inspect the System

```bash
ros2 node list
ros2 topic list
ros2 service list
ros2 param list /supervisor_node
```

---

## Tests

Run the unit tests inside the container:

```bash
colcon test --packages-select sensor_monitor sensor_monitor_perception
colcon test-result --verbose
```

The project uses GoogleTest to test the core C++ logic independently of ROS 2.

### SafetyLogic

Tests cover:

- Initial state.
- WARNING transitions and recovery.
- Consecutive samples required for FAULT.
- Latched FAULT behaviour.
- Safe fault reset.
- Rejection of invalid reset requests.

### ThermalModel

Tests cover:

- Initial temperature at ambient temperature.
- Temperature increase under motor load.
- Convergence towards steady-state temperature.
- Cooling without motor load.
- Zero time-step behaviour.

### ColorDetector

Tests cover:

- Detection of the target colour.
- Rejection of unrelated colours.
- Detection using synthetic images.
- Correct calculation of target position and area.

### ServoLogic

Tests cover:

- SEARCH behaviour when the target is not detected.
- ALIGN behaviour when the target is off-centre.
- APPROACH behaviour when the target is aligned.
- REACHED transition at the target-area threshold.
- Hysteresis around the REACHED threshold.
- Handling of temporary detection dropouts.

---

## Continuous Integration

GitHub Actions automatically builds the Docker image, compiles the ROS 2 workspace, and runs the tests on pushes to `main` and pull requests.

The CI pipeline verifies the Docker build, ROS 2 compilation, and unit tests. It does not currently run the Gazebo simulation as part of the automated workflow.

---

## Roadmap

- Use `CameraInfo` instead of a hard-coded camera FOV.
- Integrate a depth camera for metric distance estimation.
- Detect the visual target during Nav2 patrol and interrupt navigation when necessary.
- Combine visual servoing with LiDAR-based obstacle avoidance.
- Introduce lifecycle nodes.
- Add ROS 2 diagnostics.
- Add rosbag2 recording and analysis.
- Add hysteresis between `OK` and `WARNING`.
- Explore `ros2_control` integration as an alternative to the Gazebo DiffDrive plugin.

---

## License

Apache-2.0