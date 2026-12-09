import cv2
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage


class ImagePublisher(Node):
    def __init__(self):
        super().__init__('image_publisher')

        self.publisher_ = self.create_publisher(
            CompressedImage,
            '/video_frames/compressed',
            10
        )
        self.info_publisher_ = self.create_publisher(
            CameraInfo,
            '/video_frames/camera_info',
            10
        )

        self.camera_loc = '/dev/video0'
        self.cap = cv2.VideoCapture(self.camera_loc, cv2.CAP_V4L2)

        if not self.cap.isOpened():
            raise RuntimeError(f'Could not open camera at {self.camera_loc}')

        # Optional: Load real calibration values from a ROS camera_calibration YAML file
        self.declare_parameter('camera_info_url', '')
        self.calibration_data = self._load_calibration(
            self.get_parameter('camera_info_url').value
        )

        self.timer = self.create_timer(0.1, self.publish_images)

        self.get_logger().info(
            'Publishing compressed images on /video_frames/compressed and /video_frames/camera_info'
        )

    def _load_calibration(self, yaml_path: str):
        if not yaml_path:
            return None
        try:
            import yaml
            with open(yaml_path, 'r') as f:
                data = yaml.safe_load(f)
            self.get_logger().info(f'Loaded camera calibration from {yaml_path}')
            return data
        except Exception as e:
            self.get_logger().warning(f'Failed to load calibration YAML ({e}); using fallback intrinsics.')
            return None

    def publish_images(self):
        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().warning('Failed to capture image')
            return

        # cv2.imencode expects BGR natively
        success, encoded = cv2.imencode(
            '.jpg',
            frame,
            [cv2.IMWRITE_JPEG_QUALITY, 70]
        )

        if not success:
            self.get_logger().warning('JPEG compression failed')
            return

        now = self.get_clock().now().to_msg()
        height, width = frame.shape[:2]

        msg = CompressedImage()
        msg.header.stamp = now
        msg.header.frame_id = 'camera_optical_frame'
        msg.format = 'bgr8; jpeg compressed bgr8'
        msg.data = encoded.tobytes()

        info_msg = CameraInfo()
        info_msg.header = msg.header  # Identical timestamp & frame_id required by apriltag_ros
        info_msg.width = width
        info_msg.height = height

        if self.calibration_data:
            info_msg.distortion_model = self.calibration_data.get('distortion_model', 'plumb_bob')
            info_msg.d = [float(x) for x in self.calibration_data['distortion_coefficients']['data']]
            info_msg.k = [float(x) for x in self.calibration_data['camera_matrix']['data']]
            info_msg.r = [float(x) for x in self.calibration_data['rectification_matrix']['data']]
            info_msg.p = [float(x) for x in self.calibration_data['projection_matrix']['data']]
        else:
            info_msg.distortion_model = 'plumb_bob'
            info_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]

            # Approximate intrinsics (replace with calibrated values for accurate 3D depth)
            fx = fy = float(width)
            cx, cy = width / 2.0, height / 2.0
            info_msg.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info_msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info_msg.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]

        self.publisher_.publish(msg)
        self.info_publisher_.publish(info_msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = ImagePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError) as e:
        if str(e):
            print(e)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
