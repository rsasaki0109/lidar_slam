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

"""Start the lifelong mapping node (README.md)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Return the node with its files and store as launch arguments."""
    config = os.path.join(get_package_share_directory('lidarslam_lifelong'), 'config',
                          'lifelong.yaml')
    backend = ParameterValue([LaunchConfiguration('backend_params_file')], value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('store', description='store directory (made when missing)'),
        DeclareLaunchArgument('out_dir', description="directory for this run's own files"),
        DeclareLaunchArgument('odometry_params_file', description='RKO-LIO parameter file'),
        DeclareLaunchArgument('backend_params_file', description='graph_based_slam preset'),
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('start', default_value='initial_pose'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='lidarslam_lifelong', executable='lifelong_node', name='lidarslam_lifelong',
             output='screen',
             # Ctrl-C finishes the session and adds it to the store before the node leaves.
             sigterm_timeout='600', sigkill_timeout='30',
             parameters=[LaunchConfiguration('params_file'), {
                 'store': LaunchConfiguration('store'),
                 'out_dir': LaunchConfiguration('out_dir'),
                 'odometry_params_file': LaunchConfiguration('odometry_params_file'),
                 'backend_params_files': [backend],
                 'start': LaunchConfiguration('start'),
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                value_type=bool)}]),
    ])
