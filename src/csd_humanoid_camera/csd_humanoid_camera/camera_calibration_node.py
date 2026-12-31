
import os
import cv2
import yaml
import rclpy
import numpy as np

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraCalibrationNode(Node):

    def __init__(self):
        super().__init__('camera_calibration_node')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('checkerboard_width', 9)
        self.declare_parameter('checkerboard_height', 9)
        self.declare_parameter('square_size', 0.033)
        self.declare_parameter('required_images', 25)
        self.declare_parameter(
            'output_file',
            os.path.expanduser(
                '~/CSD_humanoid/camera_calibration.yaml'
            )
        )

        self.image_topic = self.get_parameter(
            'image_topic'
        ).value

        self.board_size = (
            self.get_parameter('checkerboard_width').value,
            self.get_parameter('checkerboard_height').value
        )

        self.square_size = self.get_parameter(
            'square_size'
        ).value

        self.required_images = self.get_parameter(
            'required_images'
        ).value

        self.output_file = os.path.expanduser(
            self.get_parameter('output_file').value
        )

        self.bridge = CvBridge()

        self.object_points = []
        self.image_points = []

        self.latest_frame = None
        self.image_size = None
        self.saved_count = 0

        self.objp = np.zeros(
            (self.board_size[0] * self.board_size[1], 3),
            np.float32
        )

        self.objp[:, :2] = np.mgrid[
            0:self.board_size[0],
            0:self.board_size[1]
        ].T.reshape(-1, 2)

        self.objp *= self.square_size

        self.subscription = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.2,
            self.process_frame
        )

        self.get_logger().info(
            'Camera Calibration Node started.'
        )

        self.get_logger().info(
            f'Subscribing: {self.image_topic}'
        )

        self.get_logger().info(
            f'Checkerboard: {self.board_size}'
        )

        self.get_logger().info(
            'Press SPACE to capture a calibration image.'
        )

        self.get_logger().info(
            'Press C to calculate calibration.'
        )

        self.get_logger().info(
            'Press Q to quit.'
        )

    def image_callback(self, msg):

        try:
            self.latest_frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

        except Exception as error:
            self.get_logger().error(str(error))

    def process_frame(self):

        if self.latest_frame is None:
            return

        frame = self.latest_frame.copy()

        gray = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2GRAY
        )

        found, corners = cv2.findChessboardCornersSB(
            gray,
            self.board_size
        )

        if found:
            cv2.drawChessboardCorners(
                frame,
                self.board_size,
                corners,
                found
            )

            status = 'CHECKERBOARD DETECTED'

        else:
            status = 'CHECKERBOARD NOT DETECTED'

        cv2.putText(
            frame,
            status,
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0) if found else (0, 0, 255),
            2
        )

        cv2.putText(
            frame,
            f'Images: {self.saved_count}/{self.required_images}',
            (20, 80),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (255, 255, 0),
            2
        )
        display_frame = cv2.resize(
            frame,
            (960, 540)
        )
        cv2.imshow(
            'KH-HUMANOID Camera Calibration',
            display_frame
        )

        key = cv2.waitKey(1) & 0xFF

        if key == ord('q'):
            self.get_logger().info('Calibration tool stopped.')
            rclpy.shutdown()
            return

        if key == ord(' ') and found:
            self.capture_image(corners, gray.shape[::-1])

        if key == ord('c'):
            self.calculate_calibration()

    def capture_image(self, corners, image_size):

        if self.saved_count >= self.required_images:
            self.get_logger().warning(
                'Required image count already reached.'
            )
            return

        self.object_points.append(self.objp.copy())
        self.image_points.append(corners.copy())

        self.image_size = image_size
        self.saved_count += 1

        self.get_logger().info(
            f'Captured calibration image '
            f'{self.saved_count}/{self.required_images}'
        )

    def calculate_calibration(self):

        if self.saved_count < 10:
            self.get_logger().warning(
                'Capture at least 10 images first.'
            )
            return

        self.get_logger().info(
            'Calculating camera calibration...'
        )

        try:
            result = cv2.calibrateCamera(
                self.object_points,
                self.image_points,
                self.image_size,
                None,
                None
            )

            rms, camera_matrix, distortion, rvecs, tvecs = result

            os.makedirs(
                os.path.dirname(self.output_file),
                exist_ok=True
            )

            calibration_data = {
                'image_width': int(self.image_size[0]),
                'image_height': int(self.image_size[1]),
                'camera_matrix': camera_matrix.tolist(),
                'distortion_coefficients': distortion.tolist(),
                'reprojection_error': float(rms),
                'checkerboard': {
                    'inner_corners': list(self.board_size),
                    'square_size_m': float(self.square_size)
                }
            }

            with open(
                self.output_file,
                'w',
                encoding='utf-8'
            ) as file:
                yaml.safe_dump(
                    calibration_data,
                    file,
                    sort_keys=False
                )

            self.get_logger().info(
                f'Calibration completed. RMS: {rms:.5f}'
            )

            self.get_logger().info(
                f'Saved: {self.output_file}'
            )

        except Exception as error:
            self.get_logger().error(
                f'Calibration failed: {error}'
            )

    def destroy_node(self):

        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = CameraCalibrationNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
