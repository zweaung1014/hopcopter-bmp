import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import math

import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


class RobotTFBroadcaster(Node):
    """world -> crazyflie_0/base_link from /cf_1/pose, and a static base_link -> LiDAR frame."""

    def __init__(self):
        super().__init__('robot_tf_broadcaster')

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)

        self.pose_subscription = self.create_subscription(
            PoseStamped,
            '/cf_1/pose',
            self.pose_callback,
            qos_profile_sensor_data
        )

        self.publish_static_transforms()

        self.get_logger().info('Robot TF broadcaster initialized.')

    def pose_callback(self, msg: PoseStamped):
        """Broadcast world -> crazyflie_0/base_link at the pose."""
        try:
            transform = TransformStamped()

            transform.header.stamp = msg.header.stamp
            transform.header.frame_id = 'world'
            transform.child_frame_id = 'crazyflie_0/base_link'

            transform.transform.translation.x = msg.pose.position.x
            transform.transform.translation.y = msg.pose.position.y
            transform.transform.translation.z = msg.pose.position.z

            transform.transform.rotation = msg.pose.orientation

            self.tf_broadcaster.sendTransform(transform)

        except Exception as e:
            self.get_logger().error(f'Error in pose_callback: {str(e)}')

    def publish_static_transforms(self):
        """The static base_link -> LiDAR transform: 0.4 m up, pitched 15 deg forward. This is the
        old 15-deg-pitched sensor; the model's Mid-360 is now rolled 180 deg (frame cf_N/lidar)."""
        try:
            lidar_transform = TransformStamped()

            lidar_transform.header.stamp = self.get_clock().now().to_msg()
            lidar_transform.header.frame_id = 'crazyflie_0/base_link'
            lidar_transform.child_frame_id = 'crazyflie_0/lidar/lidar_sensor'

            lidar_transform.transform.translation.x = 0.0
            lidar_transform.transform.translation.y = 0.0
            lidar_transform.transform.translation.z = 0.4

            half_angle = 0.2618 / 2.0  # 15 deg about y
            lidar_transform.transform.rotation.x = 0.0
            lidar_transform.transform.rotation.y = math.sin(half_angle)
            lidar_transform.transform.rotation.z = 0.0
            lidar_transform.transform.rotation.w = math.cos(half_angle)

            self.static_tf_broadcaster.sendTransform(lidar_transform)

            self.get_logger().info('Published static transforms.')

        except Exception as e:
            self.get_logger().error(f'Error publishing static transforms: {str(e)}')


def main(args=None):
    rclpy.init(args=args)

    try:
        node = RobotTFBroadcaster()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error in main: {str(e)}')
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
