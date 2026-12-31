
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class LidarPointCloudNode(Node):

    def __init__(self):
        super().__init__('lidar_pointcloud_node')

        self.publisher = self.create_publisher(
            PointCloud2,
            '/pcl_objects',
            10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.get_logger().info(
            'PointCloud converter started: /scan -> /pcl_objects'
        )

    def scan_callback(self, msg):

        points = []

        for index, distance in enumerate(msg.ranges):

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            angle = msg.angle_min + index * msg.angle_increment

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            points.append((x, y, 0.0))

        cloud = point_cloud2.create_cloud_xyz32(
            msg.header,
            points
        )

        self.publisher.publish(cloud)


def main(args=None):

    rclpy.init(args=args)
    node = LidarPointCloudNode()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
