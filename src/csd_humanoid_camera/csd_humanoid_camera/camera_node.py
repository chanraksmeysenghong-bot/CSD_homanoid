
import cv2
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraNode(Node):

    def __init__(self):
        super().__init__('csd_humanoid_camera_node')

        # Camera parameters
        self.declare_parameter('width', 1920)
        self.declare_parameter('height', 1080)
        self.declare_parameter('fps', 30)
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('topic', '/camera/image_raw')

        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.fps = self.get_parameter('fps').value
        self.frame_id = self.get_parameter('frame_id').value
        self.topic = self.get_parameter('topic').value

        # NVIDIA Argus GStreamer pipeline
        pipeline = (
            'nvarguscamerasrc sensor-id=0 ! '
            f'video/x-raw(memory:NVMM), width={self.width}, '
            f'height={self.height}, framerate={self.fps}/1 ! '
            'nvvidconv ! '
            'video/x-raw, format=BGRx ! '
            'videoconvert ! '
            'video/x-raw, format=BGR ! '
            'appsink drop=true max-buffers=1 sync=false'
        )

        self.get_logger().info('Opening IMX219 Camera...')

        self.cap = cv2.VideoCapture(
            pipeline,
            cv2.CAP_GSTREAMER
        )

        if not self.cap.isOpened():
            self.get_logger().error(
                'Cannot open IMX219 Camera using GStreamer!'
            )
            raise RuntimeError('Camera initialization failed')

        self.bridge = CvBridge()

        self.publisher = self.create_publisher(
            Image,
            self.topic,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            1.0 / self.fps,
            self.publish_frame
        )

        self.frame_count = 0

        self.get_logger().info(
            f'Camera started: {self.width}x{self.height} '
            f'@ {self.fps} FPS'
        )
        self.get_logger().info(
            f'Publishing ROS 2 topic: {self.topic}'
        )

    def publish_frame(self):

        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().warning(
                'Failed to capture camera frame'
            )
            return

        msg = self.bridge.cv2_to_imgmsg(
            frame,
            encoding='bgr8'
        )

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        self.publisher.publish(msg)

        self.frame_count += 1

        if self.frame_count % 30 == 0:
            self.get_logger().info(
                f'Published {self.frame_count} frames'
            )

    def destroy_node(self):

        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = CameraNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(f'Camera Node Error: {error}')

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
