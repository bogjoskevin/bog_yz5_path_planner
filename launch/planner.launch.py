import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('bog_yz5_path_planner')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'planner.rviz')

    return LaunchDescription([
        Node(
            package='bog_yz5_path_planner',
            executable='grid_map_node',
            name='grid_map_node',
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
            output='screen',
        ),
    ])
