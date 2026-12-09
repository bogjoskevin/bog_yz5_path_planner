from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'bog_yz5_path_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*launch.[pxy][yma]*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bog_yz5',
    maintainer_email='326966347+bogjoskevin@users.noreply.github.com',
    description='2D racs-alapu utvonaltervezo es RViz2 vizualizacio',
    license='GNU General Public License v3.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'grid_map_node = bog_yz5_path_planner.grid_map_node:main',
            'astar_planner_node = bog_yz5_path_planner.astar_planner_node:main',
            'robot_sim_node = bog_yz5_path_planner.robot_sim_node:main',
        ],
    },
)
