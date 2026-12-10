#!/usr/bin/env python
############################################################################
#
#   Copyright (C) 2022 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

__author__ = "Jaeyoung Lim"
__contact__ = "jalim@ethz.ch"

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """Quadrotor MPC, on Gazebo sim time.

    Arguments:
      rviz (default true): also start RViz, its target-pose marker and px4_offboard's visualizer.
                           test_mpc_headless.sh uses rviz:=false.
      use_sim_time (default true): run every node on Gazebo's clock (bridged to /clock by
                           gz_clock_bridge). PX4 must then run with UXRCE_DDS_SYNCT=0, so it reads
                           message timestamps as its own (sim) clock; the launch scripts set that.
    """
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': use_sim_time}

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(
            package='px4_mpc',
            executable='gz_clock_bridge',
            name='gz_clock_bridge',
            output='screen',
            emulate_tty=True,
            # The source of /clock: runs on wall time itself.
            condition=IfCondition(use_sim_time),
        ),
        Node(
            package='px4_mpc',
            namespace='px4_mpc',
            executable='mpc_quadrotor',
            name='mpc_quadrotor',
            output='screen',
            emulate_tty=True,
            parameters=[sim_time],
        ),
        Node(
            package='px4_mpc',
            namespace='',  # RViz config expects /rviz_target_pose_marker
            executable='rviz_pos_marker',
            name='rviz_pos_marker',
            output='screen',
            emulate_tty=True,
            parameters=[sim_time],
            condition=IfCondition(rviz),
        ),
        Node(
            package='px4_offboard',
            namespace='',  # visualizer uses relative fmu/... topics; RViz expects /px4_visualizer/...
            executable='visualizer',
            name='visualizer',
            parameters=[sim_time],
            condition=IfCondition(rviz),
        ),
        Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', [os.path.join(get_package_share_directory('px4_mpc'), 'config.rviz')]],
            parameters=[sim_time],
            condition=IfCondition(rviz),
        ),
    ])
