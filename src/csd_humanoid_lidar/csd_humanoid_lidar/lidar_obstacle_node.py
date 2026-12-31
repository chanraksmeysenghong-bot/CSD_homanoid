
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class LidarObstacleNode(Node):

    def __init__(self):
        super().__init__('lidar_obstacle_node')

        # Detection parameters
        self.declare_parameter('warning_distance', 1.0)
        self.declare_parameter('danger_distance', 0.5)

        self.warning_distance = (
            self.get_parameter('warning_distance').value
        )
        self.danger_distance = (
            self.get_parameter('danger_distance').value
        )

        # Subscribe to RPLIDAR scan data
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.last_log_time = self.get_clock().now()

        self.get_logger().info(
            '360-degree LiDAR Obstacle Detection started.'
        )
        self.get_logger().info('Waiting for /scan data...')

    def scan_callback(self, msg):

        sectors = {
            'front': [],
            'left': [],
            'right': [],
            'rear': [],
            '360': []
        }

        for index, distance in enumerate(msg.ranges):

            # Ignore invalid measurements
            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            angle = msg.angle_min + index * msg.angle_increment

            # Normalize angle to [-pi, pi]
            angle = math.atan2(math.sin(angle), math.cos(angle))
            angle_deg = math.degrees(angle)

            sectors['360'].append(distance)

            if -30.0 <= angle_deg <= 30.0:
                sectors['front'].append(distance)

            elif 30.0 < angle_deg <= 150.0:
                sectors['left'].append(distance)

            elif -150.0 <= angle_deg < -30.0:
                sectors['right'].append(distance)

            else:
                sectors['rear'].append(distance)

        # Report minimum distance in each sector
        now = self.get_clock().now()

        if (now - self.last_log_time).nanoseconds < 1_000_000_000:
            return

        self.last_log_time = now

        self.get_logger().info('===== LIDAR OBSTACLE STATUS =====')

        for name, distances in sectors.items():

            if not distances:
                self.get_logger().info(
                    f'{name.upper()}: NO VALID MEASUREMENT'
                )
                continue

            min_distance = min(distances)

            if min_distance <= self.danger_distance:
                status = 'DANGER'

            elif min_distance <= self.warning_distance:
                status = 'WARNING'

            else:
                status = 'CLEAR'

            self.get_logger().info(
                f'{name.upper()}: '
                f'{min_distance:.2f} m | {status}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = LidarObstacleNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
