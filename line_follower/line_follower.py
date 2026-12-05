#!/usr/bin/env python3
"""Simple camera-based line follower for TurtleBot3 (ROS 2 Humble).

Subscribes to a CompressedImage topic (default: /video_frames/compressed),
finds a dark line on a light floor in the bottom part of the frame, and steers
toward it with a proportional controller.
"""
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')

        # Tunable parameters (override with --ros-args -p name:=value)
        self.declare_parameter('image_topic', '/video_frames/compressed')
        self.declare_parameter('linear_speed', 0.05)     # m/s
        self.declare_parameter('kp', 0.003)              # angular gain (rad/s per pixel)
        self.declare_parameter('threshold', 80)          # 0-255, line is darker than this
        self.declare_parameter('roi_top_fraction', 0.6)  # use bottom 40% of image
        self.declare_parameter('show_debug', True)

        topic = self.get_parameter('image_topic').value
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(CompressedImage, topic, self.image_cb, 10)
        self.get_logger().info(f'Line follower listening on {topic}')

    def image_cb(self, msg: CompressedImage):
        # Decode the JPEG bytes into an OpenCV image
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warn('Could not decode image')
            return
        h, w = frame.shape[:2]

        top = int(h * self.get_parameter('roi_top_fraction').value)
        roi = frame[top:h, :]

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5, 5), 0)
        thresh = self.get_parameter('threshold').value
        mask = (gray < thresh).astype(np.uint8) * 255  # dark line -> white

        m = cv2.moments(mask)
        cmd = Twist()

        if m['m00'] > 255 * 200:  # at least ~200 line pixels found
            cx = int(m['m10'] / m['m00'])
            error = (w / 2) - cx  # positive -> line is to the left
            cmd.linear.x = self.get_parameter('linear_speed').value
            cmd.angular.z = self.get_parameter('kp').value * error
            if self.get_parameter('show_debug').value:
                cv2.circle(roi, (cx, roi.shape[0] // 2), 6, (0, 0, 255), -1)
        else:
            # Line lost: stop and rotate slowly to search
            cmd.linear.x = 0.0
            cmd.angular.z = 0.3

        self.cmd_pub.publish(cmd)

        # if self.get_parameter('show_debug').value:
        #     cv2.imshow('roi', roi)
        #     cv2.imshow('mask', mask)
        #     cv2.waitKey(1)

    def stop(self):
        self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()