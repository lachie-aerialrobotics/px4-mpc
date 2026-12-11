#!/usr/bin/env python
"""Publish Gazebo's simulation clock on ROS 2 /clock, so nodes can run with use_sim_time.

Gazebo Harmonic (gz-sim 8) is not supported by the ros_gz_bridge packaged for ROS 2 Humble
(that one targets Gazebo Fortress), so this reads the gz-transport clock directly with the
Harmonic Python bindings (python3-gz-transport13, python3-gz-msgs10).

Parameters:
  gz_topic (str): gz clock topic; default '' = the first /world/<name>/clock that appears
  (whichever world PX4 started: default, sea, ...).

This node itself must run on wall time (use_sim_time false): it is the source of /clock.
Gazebo must be reachable on the same GZ_IP / GZ_PARTITION as PX4 uses (GZ_IP=127.0.0.1).
"""

import os

# gz-msgs10's Python code was generated for the system protobuf (3.12), but a newer protobuf
# pip-installed in ~/.local (pulled in by tensorboard) is imported first and refuses it
# ("Descriptors cannot be created directly"). The pure-Python implementation accepts it.
# Must be set before anything imports protobuf; the clock messages are tiny, so speed is fine.
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')

import re

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402

from gz.transport13 import Node as GzNode  # noqa: E402
from gz.msgs10.clock_pb2 import Clock as GzClock  # noqa: E402


class GzClockBridge(Node):
    def __init__(self):
        super().__init__('gz_clock_bridge')
        self.declare_parameter('gz_topic', '')
        self.gz_topic = self.get_parameter('gz_topic').value

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.clock_pub = self.create_publisher(Clock, '/clock', qos)

        self.gz_node = GzNode()
        self.received = False
        # Don't subscribe until Gazebo publishes the clock: PX4's startup decides whether to launch
        # Gazebo by looking for any /world/*/clock in `gz topic -l`, which also lists subscribers.
        # Subscribing early makes PX4 think Gazebo is already running, and it then waits forever.
        self.wait_timer = self.create_timer(0.5, self.try_subscribe)
        self.get_logger().info(f'waiting for Gazebo to publish {self.gz_topic or "/world/*/clock"}')

    def try_subscribe(self):
        topics = self.gz_node.topic_list()
        if not self.gz_topic:
            found = [t for t in topics if re.match(r'^/world/[^/]+/clock$', t)]
            if not found:
                return
            self.gz_topic = found[0]
        elif self.gz_topic not in topics:
            return
        self.wait_timer.cancel()
        if not self.gz_node.subscribe(GzClock, self.gz_topic, self.on_gz_clock):
            raise RuntimeError(f'could not subscribe to gz topic {self.gz_topic}')
        self.get_logger().info(f'bridging gz {self.gz_topic} -> ROS /clock')

    def on_gz_clock(self, msg):
        # Called from a gz-transport thread; publishing from here is fine.
        out = Clock()
        out.clock.sec = msg.sim.sec
        out.clock.nanosec = msg.sim.nsec
        self.clock_pub.publish(out)
        if not self.received:
            self.received = True
            self.get_logger().info('receiving Gazebo sim clock')


def main(args=None):
    rclpy.init(args=args)
    node = GzClockBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
