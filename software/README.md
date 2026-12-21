# Raspberry Pi software

Target environment: Ubuntu 24.04 and ROS 2 Jazzy on a Raspberry Pi 5. No rover packages or launch files are included yet.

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

## Package plan

Keep ROS packages under `software/ros2_ws/src/`. Start with a base bridge and robot description. Add sensor drivers, mapping and navigation as the [tests](../tests/README.md) become available.

Document dependencies, configuration, launch commands, device names and expected topic rates with each package. Compare the live topic list to the [interface proposal](../docs/architecture/interfaces.md).
