import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    # 1️⃣ Start Nav2 bringup (NO params file)
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'navigation_launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam': 'true',   # IMPORTANT since you're using a live map
        }.items()
    )

    # 2️⃣ Frontier + goal sender (start AFTER Nav2)
    contour_frontier = Node(
        package='my_bot',
        executable='contour_frontier_explorer.py',
        name='contour_frontier_explorer',
        output='screen',
        emulate_tty=True
    )

    nav2_goal_sender = Node(
        package='my_bot',
        executable='nav2.py',
        name='nav2_goal_sender',
        output='screen',
        emulate_tty=True
    )

    delayed_scripts = TimerAction(
        period=15.0,  # give Nav2 time to activate lifecycle
        actions=[contour_frontier, nav2_goal_sender]
    )

    return LaunchDescription([
        nav2_bringup,
        delayed_scripts
    ])
