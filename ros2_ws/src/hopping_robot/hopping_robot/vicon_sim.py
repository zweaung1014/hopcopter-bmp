#!/usr/bin/env python3
"""A Vicon for the simulation: Gazebo's ground-truth pose as vicon_receiver/Position.

hopcopter takes its pose from Vicon, as hopcopter_vicon_ros.py (lsongcityu/crazyflie_hopcopter)
does. In the simulation this node publishes it from the bridged Gazebo odometry (/cf_0/odom,
200 Hz) the way lsongcityu/ros2-vicon-receiver publishes a lab frame:
- the topic is /<namespace>/<subject>/<segment>, by default /vicon/lidar_hopper/lidar_hopper;
- the position is in mm, the quaternion is x_rot, y_rot, z_rot, w;
- frame_number counts frames, and translation_type is 'Global'.

The receiver stamps each frame with its PC clock as it publishes it. This node stamps it with the
Gazebo sample's sim time instead: the controller differentiates the position on these stamps, and
the LiDAR mapper reads the foot contacts hopcopter stamps with them on sim time.

Parameters: subject, segment, namespace, odom_topic, and decimation (publish every n-th odom
message: 2 makes a 100 Hz Vicon).
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from vicon_receiver.msg import Position


class ViconSim(Node):

    def __init__(self):
        super().__init__('vicon_sim')
        self.subject = self.declare_parameter('subject', 'lidar_hopper').value
        self.segment = self.declare_parameter('segment', 'lidar_hopper').value
        namespace = self.declare_parameter('namespace', 'vicon').value
        odom_topic = self.declare_parameter('odom_topic', '/cf_0/odom').value
        self.decimation = max(1, int(self.declare_parameter('decimation', 1).value))
        topic = f'/{namespace}/{self.subject}/{self.segment}'
        # Queue 10, as the receiver's publisher
        self.pub = self.create_publisher(Position, topic, 10)
        self.sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 50)
        self.n_odom = 0
        self.frame_number = 0
        self.get_logger().info(f'{odom_topic} -> {topic} (every {self.decimation}. message)')

    def odom_callback(self, msg: Odometry) -> None:
        self.n_odom += 1
        if (self.n_odom - 1) % self.decimation:
            return
        self.frame_number += 1
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        out = Position()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'vicon'
        out.x_trans = p.x * 1e3
        out.y_trans = p.y * 1e3
        out.z_trans = p.z * 1e3
        out.x_rot = q.x
        out.y_rot = q.y
        out.z_rot = q.z
        out.w = q.w
        out.subject_name = self.subject
        out.segment_name = self.segment
        out.frame_number = self.frame_number % 2147483647
        out.translation_type = 'Global'
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ViconSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
