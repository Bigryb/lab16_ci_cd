import os

from ament_index_python.packages import (
    get_package_share_directory
)
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    ExecuteProcess
)
from launch_ros.actions import Node


def generate_launch_description():

    turtlebot_share = get_package_share_directory(
        'turtlebot3_gazebo'
    )

    models_path = os.path.join(
        turtlebot_share, 'models'
    )

    world_path = os.path.abspath(
        'worlds/empty_world.sdf'
    )

    resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        models_path
    )

    gazebo = ExecuteProcess(
        cmd=[
            'gz', 'sim',
            '-s',
            '-r',
            '-v', '3',
            world_path
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry'
        ],
        output='screen'
    )

    return LaunchDescription([
        resources,
        gazebo,
        bridge
    ])
