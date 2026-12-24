# ROS 2 Sensor Monitor & Safety Supervisor

![CI](https://github.com/kgkatzi/ros2-sensor-monitor/actions/workflows/ci.yml/badge.svg)

A ROS 2 Humble (C++17) project implementing a **robot safety monitoring and supervision layer**, integrated with a simulated differential-drive robot in Gazebo Fortress.

The system simulates motor temperature based on the robot's actual motion, monitors safety thresholds, and supervises velocity commands. It automatically reduces robot speed in `WARNING`, stops the robot in `FAULT`, and prevents uncontrolled motion when incoming velocity commands time out.

The project is fully containerised with Docker, uses ROS 2 custom interfaces, and includes independently unit-tested C++ safety and thermal models.

![Safety supervisor simulation](docs/demo-sim.gif)

![Autonomous navigation demo](docs/demo-navigation.gif)

## Architecture (simulation)

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Fortress (arena.sdf)"]
    R[diff-drive robot<br/>URDF/xacro]
  end
  R -- "/odom, /tf, /joint_states, /clock" --> B[ros_gz_bridge]
  B -- "/cmd_vel_safe" --> R
  B -- "/odom" --> T[thermal_node]
  T -- "/temperature<br/>Measurement" --> V[supervisor_node]
  T -- "/temperature" --> M[monitor_node]
  B2[teleop / external controller] -- "/cmd_vel_raw" --> V
  V -- "/cmd_vel_safe" --> B
  V -- "/safety_state (latched)" --> U[UI / logger]
  O[operator] -- "service /reset_fault" --> V
```

The thermal model estimates motor temperature based on the robot's actual linear and angular velocity, obtained from `/odom`.

The `thermal_node` publishes temperature measurements. Both the `monitor_node` and `supervisor_node` receive these measurements.

The supervisor acts as a safety gate between the external motion controller and the robot:

- In `OK`, velocity commands pass through unchanged.
- In `WARNING`, linear and angular velocities are scaled down.
- In `FAULT`, the robot receives zero velocity.
- If incoming commands stop arriving, the command timeout triggers a zero-velocity command.

## Architecture (autonomous navigation)

```mermaid
flowchart LR
  subgraph Gazebo["Gazebo Fortress (arena.sdf)"]
    R[diff-drive robot + gpu_lidar]
  end
  R -- "/scan /odom /tf /clock" --> B[ros_gz_bridge]
  B -- "/scan" --> N[Nav2 + AMCL]
  M[(map: arena.yaml)] --> N
  N -- "/cmd_vel" --> V[supervisor_node]
  P[patrol_node] -- "NavigateToPose action" --> N
  B -- "/odom" --> T[thermal_node]
  T -- "/temperature" --> V
  V -- "/cmd_vel_safe" --> B
  V -- "/safety_state (latched)" --> U[UI / logger]
  O[operator] -- "service /reset_fault" --> V
```

The navigation stack uses LiDAR data and the saved map to plan and execute autonomous movement. AMCL provides robot localisation, while Nav2 handles path planning and navigation.

The navigation stack does not directly control the motors. Its velocity commands pass through the safety supervisor before reaching Gazebo.

The supervisor remains independent of Nav2 and applies the same safety rules during autonomous navigation:

- `OK`: velocity commands pass through unchanged.
- `WARNING`: the robot's speed is reduced.
- `FAULT`: the robot stops.
- After an operator successfully resets a fault, autonomous patrol can resume.

## Nodes

| Node | Role |
|---|---|
| `thermal_node` | Estimates motor temperature using a first-order thermal model and robot odometry. Publishes `Measurement` messages. |
| `monitor_node` | Monitors temperature measurements and evaluates safety thresholds. |
| `supervisor_node` | Implements the safety state machine, filters velocity commands, publishes safety state and handles fault reset requests. |
| `patrol_node` | Sends autonomous navigation goals to Nav2 using the `NavigateToPose` action interface. |

## Safety States

The supervisor implements three states:

- **OK:** Velocity commands pass through unchanged.
- **WARNING:** Linear and angular velocities are scaled down.
- **FAULT:** Velocity commands are replaced with zero velocity.

The state transitions are:

`OK → WARNING → FAULT`

A FAULT state remains active until an operator explicitly requests a reset. The reset is accepted only when the latest measurement is within the safe range.

The supervisor also implements a command watchdog. If no new velocity command arrives within the configured timeout, it publishes a zero-velocity command.

## Design Decisions

- **Independent C++ models:** `ThermalModel` and `SafetyLogic` are implemented in plain C++, independently of ROS 2. This allows their logic to be unit-tested without running a ROS system or simulation.
- **Thermal model:** Motor temperature is estimated using a first-order differential equation, with heating proportional to motor load and cooling proportional to the difference between motor and ambient temperature.
- **Debouncing:** FAULT requires a configurable number of consecutive over-threshold measurements, preventing a single noisy reading from triggering a fault.
- **Latched fault:** Once triggered, FAULT cannot be cleared automatically. An operator must call the `/reset_fault` service, and the latest measurement must be safe.
- **Velocity safety gate:** The supervisor filters incoming `Twist` commands before forwarding them to `/cmd_vel_safe`. In Phase 3, it subscribes to `/cmd_vel_raw`; in Phase 4, Nav2's `/cmd_vel` output is remapped to the supervisor input.
- **Command timeout:** The supervisor republishes the last accepted command at 20 Hz and sends zero velocity when commands stop arriving. This prevents a disconnected controller from leaving the robot running.
- **QoS:** `/safety_state` uses reliable, transient-local QoS so late subscribers can receive the latest published safety state.
- **Custom interfaces:** Messages and services are defined in a separate package, `sensor_monitor_interfaces`.
- **Simulation:** Gazebo Fortress and its DiffDrive plugin are used to simulate robot motion, while `ros_gz_bridge` connects Gazebo Transport and ROS 2 topics.
- **TF tree:** The robot uses the hierarchy `odom → base_link → {wheels, casters, lidar_link}`. Gazebo provides odometry, while `robot_state_publisher` publishes the robot link transforms using joint states.
- **Simulation time:** All simulation nodes use `use_sim_time` and follow the `/clock` topic.

### Phase 4 design decisions

- **Safety gate by topic design:** The supervisor is the only publisher of `/cmd_vel_safe`, the only command topic bridged into Gazebo.
- **Nav2 untouched:** Nav2 publishes `/cmd_vel`; the supervisor subscribes through a launch remap.
- **`patrol_node`:** An asynchronous action client using callbacks rather than blocking calls. It retries failed waypoints.
- **Mapping and localisation:** SLAM Toolbox is used to build the map, while AMCL performs localisation on the saved map.
- **Known issue:** There is currently no hysteresis between `OK` and `WARNING`, so the state may fluctuate near the threshold.

## Technologies

- C++17
- ROS 2 Humble
- rclcpp
- ROS 2 custom messages and services
- Gazebo Fortress
- URDF / xacro / SDF
- ros_gz_sim and ros_gz_bridge
- Nav2
- SLAM Toolbox
- AMCL
- LiDAR
- tf2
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
├── docker/
│   └── run.sh
├── docs/
│   ├── demo-sim.gif
│   └── demo-navigation.gif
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

## Build

Inside the container:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

## Run the Simulation

### Phase 3: Safety demonstration

Launch the safety demonstration:

```bash
ros2 launch sensor_monitor_sim safety_demo.launch.py
```

To run Gazebo in headless mode:

```bash
ros2 launch sensor_monitor_sim safety_demo.launch.py headless:=true
```

The launch file starts Gazebo Fortress, the simulated robot, `ros_gz_bridge`, `thermal_node`, `monitor_node` and `supervisor_node`.

### Phase 4: Autonomous navigation

Launch the autonomous navigation stack with Gazebo and RViz:

```bash
ros2 launch sensor_monitor_sim nav.launch.py rviz:=true
```

To enable autonomous patrol:

```bash
ros2 launch sensor_monitor_sim nav.launch.py patrol:=true rviz:=true
```

The navigation launch starts the simulated robot with LiDAR, the ROS-Gazebo bridges, Nav2, AMCL, the safety supervisor and the thermal monitoring components.

The robot uses the saved map at `maps/arena.yaml` for localisation and navigation.

## Phase 4: Mapping and Navigation

### Build a map with SLAM Toolbox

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

### Autonomous patrol

Launch Nav2 and the patrol node:

```bash
ros2 launch sensor_monitor_sim nav.launch.py patrol:=true rviz:=true
```

The `patrol_node` sends navigation goals to Nav2 through the `NavigateToPose` action interface.

### Reset a latched fault

If the supervisor enters `FAULT`, an operator can request a reset:

```bash
ros2 service call /reset_fault \
  sensor_monitor_interfaces/srv/ResetFault "{}"
```

The reset is accepted only when the latest temperature measurement is within the safe range. Once reset, the patrol node can resume navigation.

## Usage Examples

### Publish velocity commands (Phase 3)

Simulate an external controller sending velocity commands:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist \
"{linear: {x: 0.5}, angular: {z: 0.5}}"
```

The supervisor receives these commands, applies the current safety rules, and forwards the filtered commands to `/cmd_vel_safe`.

### Inspect temperature

```bash
ros2 topic echo /temperature --field value
```

### Inspect safety state

```bash
ros2 topic echo /safety_state \
  --qos-durability transient_local \
  --qos-reliability reliable
```

### Inspect robot odometry

```bash
ros2 topic echo /odom
ros2 topic hz /odom
```

### Inspect LiDAR data

```bash
ros2 topic echo /scan
ros2 topic hz /scan
```

### Inspect velocity topics

```bash
ros2 topic info /cmd_vel
ros2 topic info /cmd_vel_safe
```

### Stop publishing commands

Stop the velocity command publisher with `Ctrl+C`.

If no new commands arrive within the configured timeout, the supervisor publishes zero velocity.

### Inspect the system

```bash
ros2 node list
ros2 topic list
ros2 service list
ros2 param list /supervisor_node
```

## Tests

Run the unit tests inside the container:

```bash
colcon test --packages-select sensor_monitor
colcon test-result --verbose
```

The project uses GoogleTest to test the core C++ logic independently of ROS 2.

The tests cover:

**SafetyLogic**
- Initial state.
- WARNING transitions and recovery.
- Consecutive samples required for FAULT.
- Latched FAULT behavior.
- Safe fault reset.
- Rejection of invalid reset requests.

**ThermalModel**
- Initial temperature at ambient temperature.
- Temperature increase under motor load.
- Convergence towards steady-state temperature.
- Cooling without motor load.
- Zero time-step behavior.

## Continuous Integration

GitHub Actions automatically builds the Docker image, compiles the ROS 2 workspace and runs the tests on pushes to `main` and pull requests.

The CI pipeline verifies the Docker build, ROS 2 compilation and unit tests. It does not currently run the Gazebo simulation as part of the automated workflow.

## Roadmap

- Watchdog for missing temperature measurements.
- `ros2_control` integration as an alternative to the Gazebo DiffDrive plugin.
- Lifecycle nodes.
- ROS 2 diagnostics.
- rosbag2 recording and analysis.
- Hysteresis between `OK` and `WARNING`.

## License

Apache-2.0