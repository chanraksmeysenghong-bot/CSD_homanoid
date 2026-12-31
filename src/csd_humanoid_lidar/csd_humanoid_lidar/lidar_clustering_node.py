
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


class LidarClusteringNode(Node):

    def __init__(self):
        super().__init__('lidar_clustering_node')

        self.declare_parameter('jump_distance', 0.15)
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('max_cluster_points', 500)
        self.declare_parameter('marker_diameter', 0.12)

        self.jump_distance = float(
            self.get_parameter('jump_distance').value
        )
        self.min_cluster_points = int(
            self.get_parameter('min_cluster_points').value
        )
        self.max_cluster_points = int(
            self.get_parameter('max_cluster_points').value
        )
        self.marker_diameter = float(
            self.get_parameter('marker_diameter').value
        )

        self.marker_publisher = self.create_publisher(
            MarkerArray,
            '/lidar/clusters',
            10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.last_log_time = self.get_clock().now()

        self.get_logger().info(
            'LiDAR Clustering with RViz2 Visualization started.'
        )

    def scan_callback(self, msg):

        clusters = []
        current_cluster = []
        previous_point = None

        for index, distance in enumerate(msg.ranges):

            if not math.isfinite(distance):
                if len(current_cluster) >= self.min_cluster_points:
                    clusters.append(current_cluster)

                current_cluster = []
                previous_point = None
                continue

            if distance < msg.range_min or distance > msg.range_max:
                if len(current_cluster) >= self.min_cluster_points:
                    clusters.append(current_cluster)

                current_cluster = []
                previous_point = None
                continue

            angle = msg.angle_min + index * msg.angle_increment

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)

            point = (x, y)

            if previous_point is None:
                current_cluster = [point]

            else:
                dx = x - previous_point[0]
                dy = y - previous_point[1]

                point_distance = math.hypot(dx, dy)

                if point_distance <= self.jump_distance:
                    current_cluster.append(point)

                else:
                    if len(current_cluster) >= self.min_cluster_points:
                        clusters.append(current_cluster)

                    current_cluster = [point]

            previous_point = point

        if len(current_cluster) >= self.min_cluster_points:
            clusters.append(current_cluster)

        self.publish_markers(clusters, msg.header.frame_id)
        self.publish_cluster_report(clusters)

    def publish_markers(self, clusters, frame_id):

        marker_array = MarkerArray()

        for cluster_id, cluster in enumerate(clusters):

            if len(cluster) > self.max_cluster_points:
                continue

            center_x = sum(p[0] for p in cluster) / len(cluster)
            center_y = sum(p[1] for p in cluster) / len(cluster)

            marker = Marker()

            marker.header.frame_id = frame_id
            marker.header.stamp = self.get_clock().now().to_msg()

            marker.ns = 'lidar_obstacle_clusters'
            marker.id = cluster_id

            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = center_x
            marker.pose.position.y = center_y
            marker.pose.position.z = 0.0

            marker.pose.orientation.w = 1.0

            marker.scale.x = self.marker_diameter
            marker.scale.y = self.marker_diameter
            marker.scale.z = self.marker_diameter

            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.0
            marker.color.a = 1.0

            marker.lifetime.sec = 1

            marker_array.markers.append(marker)

        # Delete old markers that are no longer present.
        # delete_marker = Marker()
        # delete_marker.header.frame_id = frame_id
        # delete_marker.header.stamp = self.get_clock().now().to_msg()
        # delete_marker.ns = 'lidar_obstacle_clusters'
        # delete_marker.action = Marker.DELETEALL

        # marker_array.markers.insert(0, delete_marker)

        self.marker_publisher.publish(marker_array)

    def publish_cluster_report(self, clusters):

        now = self.get_clock().now()

        if (now - self.last_log_time).nanoseconds < 1_000_000_000:
            return

        self.last_log_time = now

        self.get_logger().info(
            f'DETECTED CLUSTERS: {len(clusters)}'
        )

        for cluster_id, cluster in enumerate(clusters):

            if len(cluster) > self.max_cluster_points:
                continue

            center_x = sum(p[0] for p in cluster) / len(cluster)
            center_y = sum(p[1] for p in cluster) / len(cluster)

            distance = math.hypot(center_x, center_y)

            self.get_logger().info(
                f'Cluster {cluster_id}: '
                f'Points={len(cluster)}, '
                f'X={center_x:.2f} m, '
                f'Y={center_y:.2f} m, '
                f'Distance={distance:.2f} m'
            )


def main(args=None):

    rclpy.init(args=args)

    node = LidarClusteringNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
