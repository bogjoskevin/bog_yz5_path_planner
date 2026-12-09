import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('bog_yz5_path_planner')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'planner.rviz')

    map_preset_arg = DeclareLaunchArgument(
        'map_preset',
        default_value='maze',
        description='Valaszthato palya: simple, maze, slalom',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='RViz2 inditasa a launch fajlbol',
    )

    return LaunchDescription([
        map_preset_arg,
        use_rviz_arg,
        Node(
            package='bog_yz5_path_planner',
            executable='grid_map_node',
            name='grid_map_node',
            parameters=[{'map_preset': LaunchConfiguration('map_preset')}],
            output='screen',
        ),
        Node(
            package='bog_yz5_path_planner',
            executable='astar_planner_node',
            name='astar_planner_node',
            output='screen',
        ),
        Node(
            package='bog_yz5_path_planner',
            executable='robot_sim_node',
            name='robot_sim_node',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(LaunchConfiguration('use_rviz')),
            output='screen',
        ),
    ])
