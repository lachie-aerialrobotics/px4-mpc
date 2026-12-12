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
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def camera_bridge(context):
    """Bridge the Gazebo camera (camera_topic) to /camera/image_raw and /camera/camera_info.
    Only for RViz's camera panel, so skipped with rviz:=false (it costs ~0.3 CPU core)."""
    topic = LaunchConfiguration('camera_topic').perform(context).rstrip('/')
    if not topic or LaunchConfiguration('rviz').perform(context).lower() != 'true':
        return []
    return [Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        output='screen',
        arguments=[f'{topic}/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   f'{topic}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
        remappings=[(f'{topic}/image', '/camera/image_raw'),
                    (f'{topic}/camera_info', '/camera/camera_info')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )]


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
                           is then /px4_mpc/mpc_ground_target), or none: no MPC (PX4 flies in
                           its own modes, e.g. Position mode like the real remora drone).
      whales (default false): also start whale_sim (simulated whale masks on
                           /whale/ground_mask, for mpc_ground_target's whale follow), with
                           whale_scenario (random | pass | wander), whale_count, whale_seed;
                           whale_gazebo (default true) also shows them in Gazebo (gz_whales.py).
      camera_topic (default ''): Gazebo camera sensor topic, without /image (e.g.
                           /world/sea/model/x500_gimbal_0/link/camera_link/sensor/camera; the
                           launch scripts set it for models with a camera). Bridged to ROS as
                           /camera/image_raw and /camera/camera_info (shown in RViz; not
                           bridged with rviz:=false).
      siyi (default false): run siyi_sim, the SIYI A8 mini-like gimbal of the x500_siyi model
                           (stabilization, pitch rate from RC aux1, SIYI SDK on UDP 37260 and
                           H.265 RTSP on rtsp://<host>:8554/main.264); the launch scripts set it.
      sea_lighting (default false): run sea_lighting (random sun and cloud cover per run, sun glare on
                           the sea world); the launch scripts set it with the sea world.
                           It also starts sea_ripples (moving ripples on the sea surface;
                           sea_ripples_file: created once its frames are in Gazebo).
      herelink (default false): run herelink_rc: the Herelink controller (forwarded by
                           scripts/herelink_bridge.py on Windows) as PX4's RC, with the real
                           drone's RC parameters, and its gimbal wheel steering siyi_sim
                           (launch_mpc_demo.sh --herelink). herelink_ready_file: its
                           ready_file (Herelink telemetry/video held until it exists).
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
        DeclareLaunchArgument('whale_count', default_value='4'),
        DeclareLaunchArgument('whale_seed', default_value='1'),
        DeclareLaunchArgument('whale_gazebo', default_value='true'),
        DeclareLaunchArgument('camera_topic', default_value=''),
        DeclareLaunchArgument('siyi', default_value='false'),
        DeclareLaunchArgument('sea_lighting', default_value='false'),
        DeclareLaunchArgument('herelink', default_value='false'),
        DeclareLaunchArgument('herelink_ready_file', default_value=''),
        DeclareLaunchArgument('whale_spawned_file', default_value=''),
        DeclareLaunchArgument('sea_ripples_file', default_value=''),
        Node(
            package='px4_mpc',
            executable='sea_ripples',
            name='sea_ripples',
            output='screen',
            emulate_tty=True,
            parameters=[{'ready_file': ParameterValue(LaunchConfiguration('sea_ripples_file'),
                                                       value_type=str)}],
            condition=IfCondition(LaunchConfiguration('sea_lighting')),
        ),
        Node(
            package='px4_mpc',
            executable='herelink_rc',
            name='herelink_rc',
            output='screen',
            emulate_tty=True,
            parameters=[{'ready_file': ParameterValue(LaunchConfiguration('herelink_ready_file'),
                                                       value_type=str)}],
            condition=IfCondition(LaunchConfiguration('herelink')),
        ),
        Node(
            package='px4_mpc',
            executable='siyi_sim',
            name='siyi_sim',
            output='screen',
            emulate_tty=True,
            parameters=[sim_time, {'camera_topic': LaunchConfiguration('camera_topic')}],
            condition=IfCondition(LaunchConfiguration('siyi')),
        ),
        OpaqueFunction(function=camera_bridge),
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
                'gazebo': ParameterValue(LaunchConfiguration('whale_gazebo'), value_type=bool),
                'spawned_file': ParameterValue(LaunchConfiguration('whale_spawned_file'), value_type=str)}],
            condition=IfCondition(LaunchConfiguration('whales')),
        ),
        Node(
            package='px4_mpc',
            executable='sea_lighting',
            name='sea_lighting',
            output='screen',
            emulate_tty=True,
            # wall time: following /clock in Python cost ~0.3 core for a 2 Hz update
            condition=IfCondition(LaunchConfiguration('sea_lighting')),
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
            condition=LaunchConfigurationNotEquals("controller", "none"),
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
