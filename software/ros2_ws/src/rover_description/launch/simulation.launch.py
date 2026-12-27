import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory('rover_description')

    urdf_path = os.path.join(package_dir, 'urdf', 'rover.urdf.xacro')
    world_path = os.path.join(package_dir, 'worlds', 'test_world.sdf')
    rviz_path = os.path.join(package_dir, 'config', 'rover.rviz')

    robot_description = xacro.process_file(urdf_path).toxml()
    plugin_path = SetEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/jazzy/lib:' + os.environ.get(
            'GZ_SIM_SYSTEM_PLUGIN_PATH', ''
        )
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '4', world_path],
        output='screen',
        emulate_tty=True
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True}
        ],
        output='screen'
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'test_world',
            '-topic', '/robot_description',
            '-name', 'rover',
            '-z', '0.1'
        ],
        output='screen'
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    diff_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller'],
        output='screen'
    )

    spawn_complete = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_rover,
            on_exit=[joint_state_broadcaster_spawner]
        )
    )

    broadcaster_complete = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner]
        )
    )

    return LaunchDescription([
        plugin_path,
        gazebo,
        robot_state_publisher_node,
        clock_bridge,
        spawn_complete,
        broadcaster_complete,
        spawn_rover
    ])

