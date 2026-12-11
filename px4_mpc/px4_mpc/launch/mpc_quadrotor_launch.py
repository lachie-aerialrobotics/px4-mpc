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
from launch_ros.parameter_descriptions import ParameterValue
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
      use_hover_thrust_estimate, disturbance_time_constant, thrust_scale:
                           passed to mpc_quadrotor (see its parameters). thrust_scale is for
                           model-mismatch tests only. All its tunables (rate limits, thrust
                           bounds, hover thrust, weights...) can also be changed live.
      trajectory (default hover): initial MPC trajectory mode: hover | circle | joystick
                           (| ground_target with controller:=mpc_ground_target).
      controller (default mpc_quadrotor): the MPC node: mpc_quadrotor (the base MPC) or
                           mpc_ground_target (base + body-line ground-target constraint; the node
                           is then /px4_mpc/mpc_ground_target).
      whales (default false): also start whale_sim (simulated whale masks on
                           /whale/ground_mask, for mpc_ground_target's whale follow), with
                           whale_scenario (random | pass | wander), whale_count, whale_seed;
                           whale_gazebo (default true) also shows them in Gazebo (gz_whales.py).
      reconfigure (default = rviz): open rqt_reconfigure, with sliders for every MPC tunable
                           (select /px4_mpc/mpc_quadrotor). Slider ranges come from PX4's
                           parameters, read by the MPC node at startup.
    """
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_time = {'use_sim_time': use_sim_time}
    mpc_params = {
        'use_hover_thrust_estimate': ParameterValue(
            LaunchConfiguration('use_hover_thrust_estimate'), value_type=bool),
        'disturbance_time_constant': ParameterValue(
            LaunchConfiguration('disturbance_time_constant'), value_type=float),
        'thrust_scale': ParameterValue(LaunchConfiguration('thrust_scale'), value_type=float),
        'trajectory': LaunchConfiguration('trajectory'),
        # Used by mpc_ground_target only (undeclared parameters are ignored by mpc_quadrotor).
        'drag_coefficient': ParameterValue(LaunchConfiguration('drag_coefficient'), value_type=float),
    }

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('reconfigure', default_value=rviz),
        DeclareLaunchArgument('use_hover_thrust_estimate', default_value='true'),
        DeclareLaunchArgument('disturbance_time_constant', default_value='1.0'),
        DeclareLaunchArgument('thrust_scale', default_value='1.0'),
        DeclareLaunchArgument('trajectory', default_value='hover'),
        DeclareLaunchArgument('controller', default_value='mpc_quadrotor'),
        DeclareLaunchArgument('drag_coefficient', default_value='0.0'),
        DeclareLaunchArgument('whales', default_value='false'),
        DeclareLaunchArgument('whale_scenario', default_value='random'),
        DeclareLaunchArgument('whale_count', default_value='3'),
        DeclareLaunchArgument('whale_seed', default_value='1'),
        DeclareLaunchArgument('whale_gazebo', default_value='true'),
        Node(
            package='px4_mpc',
            executable='whale_sim',
            name='whale_sim',
            output='screen',
            emulate_tty=True,
            parameters=[sim_time, {
                'scenario': LaunchConfiguration('whale_scenario'),
                'num_whales': ParameterValue(LaunchConfiguration('whale_count'), value_type=int),
                'seed': ParameterValue(LaunchConfiguration('whale_seed'), value_type=int),
                'gazebo': ParameterValue(LaunchConfiguration('whale_gazebo'), value_type=bool)}],
            condition=IfCondition(LaunchConfiguration('whales')),
        ),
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
            executable=LaunchConfiguration('controller'),
            name=LaunchConfiguration('controller'),
            output='screen',
            emulate_tty=True,
            parameters=[sim_time, mpc_params],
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
        Node(
            package='rqt_reconfigure',
            executable='rqt_reconfigure',
            name='rqt_reconfigure',
            condition=IfCondition(LaunchConfiguration('reconfigure')),
        ),
    ])
