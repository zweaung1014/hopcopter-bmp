"""odom_noise: Gazebo's odometry degraded to an odometry noise level (docs/RL_hopping.md, section 5).

It runs the noise model and state paths hopsim trains and evaluates with (JumpLib/odom_noise.py) on
Gazebo's truth, so a Gazebo run at a level sees the same kind of state as hopsim's:

- path 'est' (C1, C2, R1): a pose sensor at the level (FAST-LIO-like at N1: 10 Hz, 20-50 ms late,
  white noise, drift, attitude error), fused with the base IMU by the per-axis Kalman filter;
- path 'raw' (C0): each noisy pose as it arrives, the twist the difference of the last two.

It reads /cf_0/odom (truth, 200 Hz, body-frame twist) and /cf_0/imu (1 kHz specific force) and
publishes nav_msgs/Odometry on `topics.out` (/cf_0/odom_noisy) at the odometry's rate, in
/cf_0/odom's conventions: hopcopter takes it with `topics.odom:=/cf_0/odom_noisy`. The angular
twist is passed through (hopcopter does not use it).

    ros2 run hopping_robot odom_noise --ros-args -p level:=N1 -p path:=est -p seed:=3
"""

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from hopping_robot.JumpLib.odom_noise import LEVELS, make_path, quat_xyzw_to_mat


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class OdomNoise(Node):

    def __init__(self):
        super().__init__('odom_noise')
        self.level = self.declare_parameter('level', 'N1').value
        kind = self.declare_parameter('path', 'est').value
        seed = int(self.declare_parameter('seed', 0).value)
        odom_in = self.declare_parameter('topics.odom', '/cf_0/odom').value
        imu_in = self.declare_parameter('topics.imu', '/cf_0/imu').value
        out = self.declare_parameter('topics.out', '/cf_0/odom_noisy').value
        if self.level != 'N0' and self.level not in LEVELS:
            raise ValueError(f'level must be N0 or one of {sorted(LEVELS)}, not {self.level!r}')
        if kind not in ('est', 'raw'):
            raise ValueError(f"path must be 'est' or 'raw', not {kind!r}")
        self.path = make_path(kind, self.level, np.random.default_rng(seed))
        self.pub = self.create_publisher(Odometry, out, 50)
        self.create_subscription(Odometry, odom_in, self.on_odom, 50)
        self.create_subscription(Imu, imu_in, self.on_imu, 200)
        self.n_out = 0
        self.get_logger().info(
            f'odom_noise: {odom_in} -> {out} at {self.level}, path {kind}, seed {seed}')

    def on_imu(self, msg):
        a = msg.linear_acceleration
        w = msg.angular_velocity
        self.path.imu(_stamp(msg), np.array([a.x, a.y, a.z]), np.array([w.x, w.y, w.z]))

    def on_odom(self, msg):
        t = _stamp(msg)
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        pos = np.array([p.x, p.y, p.z])
        quat = np.array([q.x, q.y, q.z, q.w])
        if not np.any(quat):
            return
        R = quat_xyzw_to_mat(quat)
        twist = np.array([v.x, v.y, v.z])
        self.path.truth(t, pos, R, R @ twist)
        res = self.path.odom(t, pos, quat, twist)
        if res is None:
            return
        stamp, pos_o, quat_o, twist_o = res
        o = Odometry()
        o.header.frame_id = msg.header.frame_id
        o.child_frame_id = msg.child_frame_id
        sec = int(stamp)
        o.header.stamp.sec = sec
        o.header.stamp.nanosec = int(round((stamp - sec) * 1e9)) % 1000000000
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = (float(x) for x in pos_o)
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z,
         o.pose.pose.orientation.w) = (float(x) for x in quat_o)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = (float(x) for x in twist_o)
        o.twist.twist.angular = msg.twist.twist.angular
        self.pub.publish(o)
        self.n_out += 1
        if self.n_out == 1:
            self.get_logger().info('odom_noise: first estimate out')


def main():
    rclpy.init()
    node = OdomNoise()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
