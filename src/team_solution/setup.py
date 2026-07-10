from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'team_solution'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Required ament index marker
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # Package.xml must be in share/
        ('share/' + package_name, ['package.xml']),
        # Install all launch files
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        # Install all rviz files
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoboticsClub',
    maintainer_email='robotics@iitdh.com',
    description='SOI Cartographer – Autonomous Multi-Robot Mapping Solution',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Executable name = team_solution.module:main_function
            # colcon installs these as actual executable wrapper scripts
            # (not symlinks – always have correct permissions)
            'robot_controller = team_solution.robot_controller:main',
            'coordination_node = team_solution.coordination_node:main',
            'map_merger_node   = team_solution.map_merger_node:main',
        ],
    },
)
