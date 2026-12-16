"""Launch the SLAM health monitor (runtime failure detection, /diagnostics)."""

# Copyright 2026 Sasaki
# All rights reserved.
#
# Software License Agreement (BSD 2-Clause Simplified License)
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Create the slam_health_monitor launch description."""
    default_params = os.path.join(
        get_package_share_directory('graph_based_slam'),
        'param',
        'slam_health_monitor.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to the slam_health_monitor parameter file.',
        ),
        DeclareLaunchArgument(
            'lidar_topic',
            default_value='',
            description='PointCloud2 topic to check (empty = off).',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='',
            description='IMU topic to check; also enables the odometry/gyro cross-check.',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='',
            description='nav_msgs/Odometry topic to check (empty = off).',
        ),
        DeclareLaunchArgument(
            'sector_topic',
            default_value='',
            description=(
                "RKO-LIO's sector consistency (geometry_msgs/Vector3Stamped, published with "
                'point_to_plane_diagnostics; empty = off).'
            ),
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time (/clock).',
        ),
        Node(
            package='graph_based_slam',
            executable='slam_health_monitor_node',
            name='slam_health_monitor',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'lidar_topic': LaunchConfiguration('lidar_topic'),
                    'imu_topic': LaunchConfiguration('imu_topic'),
                    'odom_topic': LaunchConfiguration('odom_topic'),
                    'sector_topic': LaunchConfiguration('sector_topic'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                },
            ],
            output='screen',
        ),
    ])
