# ROS2 Linux Sensor Reliability Testbed

개인 시스템 소프트웨어 프로젝트로, Ubuntu 24.04와 ROS 2 Jazzy 환경에서 가상 GNSS/IMU 센서의 데이터 경로, 장애 복구 및 I/O 성능을 검증합니다.

## Architecture

```mermaid
flowchart LR
    K[Kernel hrtimer] --> W[wait_queue / miscdevice]
    W --> G[GNSS event publisher]
    I[IMU publisher] --> D[DDS]
    G --> D
    D --> M[Sensor monitor FSM]
    G -->|timeout / ioctl START| W
    S[systemd watchdog] --> I
```

## Repository layout

- `src/mobility_sensor`: ROS 2 C++ nodes, custom message and CMake package.
- `kernel/virtual_sensor`: Linux virtual sensor module, ioctl interface, controller and reader.
- `scripts`: node launch helper.

## Build and run

Prerequisites: Ubuntu 24.04, ROS 2 Jazzy, colcon, C/C++ toolchain, Linux headers matching the running kernel, and libsystemd development headers.

```bash
sudo apt install build-essential linux-headers-$(uname -r) pkg-config libsystemd-dev python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
colcon build --packages-select mobility_sensor
source install/setup.bash
```

Build the kernel module and test utilities in a disposable Linux VM:

```bash
cd kernel/virtual_sensor
make
g++ -std=c++17 sensor_ctl.cpp -o sensor_ctl
g++ -std=c++17 sensor_reader.cpp -o sensor_reader
sudo insmod virtual_sensor.ko
ls -l /dev/virtual_sensor
```

Configure device access for the test user according to the local system's device permission policy. In separate terminals, source the ROS underlay and workspace setup before launching each node:

```bash
ros2 run mobility_sensor gnss_pub_event
ros2 run mobility_sensor imu_pub
ros2 run mobility_sensor sensor_monitor
```

Use `gnss_pub` for the polling comparison; do not run both GNSS publishers simultaneously. The monitor subscribes to `/gnss/fix` and `/imu/data`.

The following commands intentionally interrupt the virtual sensor stream for controlled recovery testing:

```bash
cd kernel/virtual_sensor
./sensor_ctl stop
./sensor_ctl start
./sensor_ctl period 100
```

Stop the test nodes before unloading the kernel module with `sudo rmmod virtual_sensor`. The systemd service definitions and network fault-injection scripts from the original experiments are not present in this source snapshot.

## Selected measured results

| Experiment | Observed result |
|---|---|
| Event-driven I/O, 30 s | Device system calls 8,769 → 587 (-93.31%); mean CPU 2.17% → 0.23% (-89.40%) |
| Driver STOP recovery, 10 trials | 10/10 successful; monitor TIMEOUT → NORMAL mean 782.94 ms |
| Kernel timer | Mean generation interval 103.99898 → 100.00038 ms |
| systemd Hang recovery, 5 trials | 5/5 successful; mean monitor recovery 3,611.43 ms |
| DDS History Depth 10 → 1 | Mean latency 949.940 → 42.210 ms with a 300 ms subscriber delay |

These are historical measurements from short virtual-sensor VM experiments, not guaranteed performance on physical hardware. CPU measurements were single runs. The DDS sample conditions differ, and the observed loss and latency trade-offs require further repeated testing.

## Scope

The project demonstrates Linux sensor I/O, ROS 2 messaging, fault detection, recovery and performance measurement. Physical sensor integration, long-term stability testing, real-time guarantees and recovery escalation remain future validation work.
