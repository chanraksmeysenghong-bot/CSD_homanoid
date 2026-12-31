
import json
import os

import cv2
import rclpy
import torch

from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

from ultralytics import YOLO


class YOLO26Node(Node):

    def __init__(self):
        super().__init__('csd_humanoid_yolo26_node')

        # Parameters
        self.declare_parameter(
            'model_path',
            '~/CSD_humanoid/yolo26n.pt'
        )
        self.declare_parameter('confidence', 0.5)
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter(
            'annotated_topic',
            '/camera/image_annotated'
        )
        self.declare_parameter(
            'detection_topic',
            '/camera/detections'
        )

        model_path = os.path.expanduser(
            self.get_parameter('model_path').value
        )

        self.confidence = float(
            self.get_parameter('confidence').value
        )

        image_topic = self.get_parameter('image_topic').value
        annotated_topic = self.get_parameter('annotated_topic').value
        detection_topic = self.get_parameter('detection_topic').value

        # Dynamic parameter callback
        self.parameter_callback_handle = (
            self.add_on_set_parameters_callback(
                self.parameter_callback
            )
        )

        # GPU check
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA GPU is not available')

        self.device = 0

        self.get_logger().info(
            f'Loading YOLO26 model: {model_path}'
        )

        self.model = YOLO(model_path)

        # ROS 2
        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data
        )

        self.image_pub = self.create_publisher(
            Image,
            annotated_topic,
            qos_profile_sensor_data
        )

        self.detection_pub = self.create_publisher(
            String,
            detection_topic,
            10
        )

        self.get_logger().info(
            f'YOLO26 Node started on GPU: '
            f'{torch.cuda.get_device_name(0)}'
        )
        self.get_logger().info(f'Subscribing: {image_topic}')
        self.get_logger().info(f'Publishing: {annotated_topic}')
        self.get_logger().info(f'Publishing: {detection_topic}')
        self.get_logger().info(
            f'Initial confidence: {self.confidence}'
        )

    def parameter_callback(self, params):

        for param in params:
            if param.name == 'confidence':

                new_confidence = float(param.value)

                if not 0.0 <= new_confidence <= 1.0:
                    return SetParametersResult(
                        successful=False,
                        reason='Confidence must be between 0.0 and 1.0'
                    )

                self.confidence = new_confidence

                self.get_logger().info(
                    f'Confidence updated to: {self.confidence}'
                )

        return SetParametersResult(successful=True)

    def image_callback(self, msg):

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            results = self.model.predict(
                source=frame,
                device=self.device,
                conf=self.confidence,
                verbose=False
            )

            result = results[0]

            annotated_frame = result.plot()

            # Publish annotated image
            output_msg = self.bridge.cv2_to_imgmsg(
                annotated_frame,
                encoding='bgr8'
            )
            output_msg.header = msg.header
            self.image_pub.publish(output_msg)

            # Collect detection information
            detections = []

            if result.boxes is not None:
                for box in result.boxes:

                    class_id = int(box.cls[0].item())
                    confidence = float(box.conf[0].item())
                    coordinates = box.xyxy[0].tolist()

                    detections.append({
                        'class_id': class_id,
                        'class_name': self.model.names[class_id],
                        'confidence': round(confidence, 4),
                        'bbox_xyxy': [
                            round(float(value), 2)
                            for value in coordinates
                        ]
                    })

            detection_msg = String()
            detection_msg.data = json.dumps({
                'frame_id': msg.header.frame_id,
                'stamp_sec': msg.header.stamp.sec,
                'detections': detections
            })

            self.detection_pub.publish(detection_msg)

        except Exception as error:
            self.get_logger().error(
                f'YOLO26 inference error: {error}'
            )


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:
        node = YOLO26Node()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except Exception as error:
        print(f'YOLO26 startup failed: {error}')

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
