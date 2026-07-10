#!/usr/bin/env python3
"""
solution.launch.py  –  SOI Cartographer Challenge
==================================================
Launches the complete team solution.

Executable names match the console_scripts keys in setup.py:
  robot_controller   → team_solution.robot_controller:main
  coordination_node  → team_solution.coordination_node:main
  map_merger_node    → team_solution.map_merger_node:main

All nodes receive use_sim_time:=True.
"""

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    sim_time = {'use_sim_time': True}

    # ── Robot 1 controller ──────────────────────────────────────────────────
    robot_1_controller = Node(
        package='team_solution',
        executable='robot_controller',          # NO .py — matches console_scripts key
        name='robot_1_controller',
        namespace='robot_1',
        parameters=[sim_time, {'robot_id': 'robot_1'}],
        output='screen',
        emulate_tty=True,
    )

    # ── Robot 2 controller ──────────────────────────────────────────────────
    robot_2_controller = Node(
        package='team_solution',
        executable='robot_controller',          # same script, different robot_id param
        name='robot_2_controller',
        namespace='robot_2',
        parameters=[sim_time, {'robot_id': 'robot_2'}],
        output='screen',
        emulate_tty=True,
    )

    # ── Coordination node ───────────────────────────────────────────────────
    coordination = Node(
        package='team_solution',
        executable='coordination_node',         # NO .py
        name='coordination_node',
        parameters=[sim_time],
        output='screen',
        emulate_tty=True,
    )

    # ── Map merger / global map publisher ──────────────────────────────────
    map_merger = Node(
        package='team_solution',
        executable='map_merger_node',           # NO .py
        name='map_merger_node',
        parameters=[sim_time],
        output='screen',
        emulate_tty=True,
    )
    # ── RViz ────────────────────────────────────────────────────────────────
    rviz_config_dir = os.path.join(get_package_share_directory('team_solution'), 'rviz')
    rviz_config_file = os.path.join(rviz_config_dir, 'solution.rviz')
    
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[sim_time],
        output='screen'
    )

    return LaunchDescription([
        SetEnvironmentVariable(name='__NV_PRIME_RENDER_OFFLOAD', value='1'),
        SetEnvironmentVariable(name='__GLX_VENDOR_LIBRARY_NAME', value='nvidia'),
        SetEnvironmentVariable(name='__EGL_VENDOR_LIBRARY_FILENAMES', value='/usr/share/glvnd/egl_vendor.d/10_nvidia.json'),
        SetEnvironmentVariable(name='VK_ICD_FILENAMES', value='/usr/share/vulkan/icd.d/nvidia_icd.json'),
        robot_1_controller,
        robot_2_controller,
        coordination,
        map_merger,
        rviz_node,
    ])
