# Raspberry Pi software

Target environment: Ubuntu 24.04 and ROS 2 Jazzy on a Raspberry Pi 5. The first follower arm nodes are in [arm](arm/). They are standalone scripts that control the real servos, not a ROS package yet. The rover model and its simulation are on the `feature/rover-description` branch.

## Environment check

From a Bash shell on the target with ROS installed:

```bash
cat /etc/os-release
uname -m
source /opt/ros/jazzy/setup.bash
echo "$ROS_DISTRO"
ros2 node list
ros2 topic list
```

Record the OS version, architecture and ROS distribution. An empty node list is expected before launch. These commands only check the environment.

## Middleware

Use [Cyclone DDS](../docs/decisions/D07-ros-middleware.md) on the Pi and every laptop:

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

`SUBNET` lets the laptop and Pi find each other on the same network. Use `LOCALHOST` when working on one machine. Add the exports to `~/.bashrc` to keep them.

## Package plan

Keep ROS packages under `software/ros2_ws/src/`. Start with a base bridge and robot description. Add sensor drivers, mapping and navigation as the [tests](../tests/README.md) become available.

| Function | Planned package |
| --- | --- |
| Base bridge | Custom `ros2_control` hardware interface over USB CDC |
| LiDAR | `sllidar_ros2`, built from source |
| Follower arm | `feetech_ros2_driver` |

Document dependencies, configuration, launch commands, device names and expected topic rates with each package. Compare the live topic list to the [interface proposal](../docs/architecture/interfaces.md).
