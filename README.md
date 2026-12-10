# ROS 2 Sensor Monitor

A small ROS 2 Humble project in C++ that simulates a temperature sensor and monitors it.
Everything runs inside Docker, so no local ROS 2 installation is required.

## Architecture

```
sensor_node  --- /temperature (std_msgs/msg/Float64, 1 Hz) --->  monitor_node
```

| Node           | Role                                                                  |
|----------------|-----------------------------------------------------------------------|
| `sensor_node`  | Timer (1 Hz) publishes a simulated temperature (~23-33 C).            |
| `monitor_node` | Subscribes to `/temperature`; logs INFO, or WARN above 30.0 C.        |

Design notes:

- One package (`sensor_monitor`), `ament_cmake`, C++17.
- The threshold is a constant in `monitor_node.cpp` (to become a parameter).
- The source is mounted into the container, so the image only needs to be built once.

## Project structure

```
.
├── Dockerfile
├── .dockerignore
├── .gitignore
└── src/sensor_monitor/
    ├── CMakeLists.txt
    ├── package.xml
    ├── include/sensor_monitor/
    ├── launch/sensor_monitor.launch.py
    └── src/
        ├── sensor_node.cpp
        └── monitor_node.cpp
```

## Requirements

- Docker (Linux, macOS, or Windows with WSL2)

## Docker

Run these on the **host**, from the repository root.

Build the image (Linux; on macOS/Windows omit the `--build-arg` options):

```bash
docker build -t ros2-sensor-monitor:humble \
  --build-arg UID=$(id -u) --build-arg GID=$(id -g) .
```

Start the container:

```bash
docker run -it --rm --name sensor_monitor_dev \
  -v "$(pwd)":/ws ros2-sensor-monitor:humble
```

Open another terminal in the running container:

```bash
docker exec -it sensor_monitor_dev bash
```

Rebuild the image from scratch:

```bash
docker build --no-cache -t ros2-sensor-monitor:humble .
```

## Build

Inside the container:

```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```

Clean build:

```bash
rm -rf build install log
```

## Run

Both nodes together:

```bash
ros2 launch sensor_monitor sensor_monitor.launch.py
```

Separately, in two terminals:

```bash
ros2 run sensor_monitor sensor_node
ros2 run sensor_monitor monitor_node
```

## Usage examples

```bash
ros2 node list
ros2 topic list
ros2 topic echo /temperature
ros2 topic info /temperature -v
ros2 topic hz /temperature
ros2 topic pub --once /temperature std_msgs/msg/Float64 "{data: 99.0}"
```

Expected monitor output:

```
[INFO] [...] [monitor_node]: Temperature OK: 28.31 C
[WARN] [...] [monitor_node]: Temperature too high: 31.02 C (threshold 30.0 C)
```

## Roadmap

- Parameters via YAML (threshold, publish rate)
- Custom messages
- More sensors
- Tests (`colcon test`, gtest)
- Control node reacting to measurements