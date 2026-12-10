#!/usr/bin/env python3

import time
import threading

import cv2
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist


class LineFollowing(Node):

    def __init__(self):
        super().__init__('line_following')

        # ---------------- CONFIGURATION ----------------

        self.image_topic = '/video_frames/compressed'
        self.cmd_vel_topic = '/cmd_vel'

        # Assumes a DARK line on a LIGHT floor.
        # Increase this value if the line is not being detected.
        self.threshold_value = 80

        # Robot movement
        self.forward_speed = 0.12
        self.max_turn_speed = 1.0

        # Proportional steering gain
        self.steering_gain = 0.7

        # Ignore detections smaller than this many pixels
        self.min_line_area = 100

        # Stop if no camera image arrives for this long
        self.camera_timeout = 1.0

        # ------------------------------------------------

        self.enabled = False
        self.last_image_time = 0.0
        self.last_error = 0.0

        self.lock = threading.Lock()

        # ROS subscribers
        self.image_sub = self.create_subscription(
            CompressedImage,
            self.image_topic,
            self.image_callback,
            10
        )

        self.gesture_sub = self.create_subscription(
            String,
            '/robot_functions',
            self.gesture_callback,
            10
        )

        self.enable_sub = self.create_subscription(
            Bool,
            '/line_following_enabled',
            self.enable_callback,
            10
        )

        # ROS publisher
        self.cmd_pub = self.create_publisher(
            Twist,
            self.cmd_vel_topic,
            10
        )

        # Watchdog timer
        self.watchdog_timer = self.create_timer(
            0.1,
            self.watchdog_callback
        )

        self.get_logger().info('Camera line-following node initialized.')
        self.get_logger().info('Open palm = enable line following.')
        self.get_logger().info('Fist = disable line following.')

    # --------------------------------------------------
    # GESTURE CONTROL
    # --------------------------------------------------

    def gesture_callback(self, msg):

        gesture = msg.data.lower().strip().replace('-', '_')

        open_palm = [
            'open_palm',
            'open palm',
            'palm',
            'five',
            'paper'
        ]

        fist = [
            'fist',
            'closed_fist',
            'closed fist',
            'rock'
        ]

        if gesture in open_palm:
            self.set_enabled(True)

        elif gesture in fist:
            self.set_enabled(False)

    def enable_callback(self, msg):
        self.set_enabled(msg.data)

    def set_enabled(self, state):

        with self.lock:
            if self.enabled == state:
                return

            self.enabled = state

        if state:
            self.last_image_time = time.time()
            self.get_logger().info('LINE FOLLOWING ENABLED')
        else:
            self.stop_robot()
            self.get_logger().info('LINE FOLLOWING DISABLED')

    # --------------------------------------------------
    # CAMERA PROCESSING
    # --------------------------------------------------

    def image_callback(self, msg):

        self.last_image_time = time.time()

        if not self.enabled:
            return

        try:
            image_data = np.frombuffer(msg.data, dtype=np.uint8)
            frame = cv2.imdecode(image_data, cv2.IMREAD_COLOR)

            if frame is None:
                return

            height, width = frame.shape[:2]

            # Process the lower portion of the image.
            roi = frame[int(height * 0.55):height, :]

            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)

            # Detect dark line.
            _, threshold = cv2.threshold(
                blurred,
                self.threshold_value,
                255,
                cv2.THRESH_BINARY_INV
            )

            # Clean up noise.
            kernel = np.ones((5, 5), np.uint8)
            threshold = cv2.morphologyEx(
                threshold,
                cv2.MORPH_OPEN,
                kernel
            )

            # Divide ROI into horizontal sections.
            roi_height = threshold.shape[0]

            sections = [
                threshold[int(roi_height * 0.65):roi_height, :],
                threshold[int(roi_height * 0.30):int(roi_height * 0.65), :],
                threshold[:int(roi_height * 0.30), :]
            ]

            centers = []
            weights = [0.6, 0.3, 0.1]

            for section in sections:

                contours, _ = cv2.findContours(
                    section,
                    cv2.RETR_EXTERNAL,
                    cv2.CHAIN_APPROX_SIMPLE
                )

                if not contours:
                    continue

                largest = max(contours, key=cv2.contourArea)

                if cv2.contourArea(largest) < self.min_line_area:
                    continue

                moments = cv2.moments(largest)

                if moments['m00'] == 0:
                    continue

                center_x = moments['m10'] / moments['m00']
                centers.append(center_x)

            if not centers:
                self.stop_robot()
                return

            # Give the closest section the greatest influence.
            if len(centers) == 1:
                target_x = centers[0]
            else:
                target_x = np.average(
                    centers,
                    weights=weights[:len(centers)]
                )

            # Normalized tracking error.
            image_center = width / 2.0
            error = (target_x - image_center) / image_center

            # PROPORTIONAL CONTROL.
            angular_z = self.steering_gain * error

            angular_z = max(
                -self.max_turn_speed,
                min(self.max_turn_speed, angular_z)
            )

            # Slow down when the line is far from center.
            speed_scale = max(0.35, 1.0 - abs(error))

            linear_x = self.forward_speed * speed_scale

            command = Twist()
            command.linear.x = linear_x
            command.angular.z = -angular_z

            self.cmd_pub.publish(command)

        except Exception as error:
            self.get_logger().error(
                f'Camera processing error: {error}'
            )
            self.stop_robot()

    # --------------------------------------------------
    # SAFETY WATCHDOG
    # --------------------------------------------------

    def watchdog_callback(self):

        if not self.enabled:
            return

        if time.time() - self.last_image_time > self.camera_timeout:
            self.stop_robot()

    # --------------------------------------------------
    # STOP ROBOT
    # --------------------------------------------------

    def stop_robot(self):

        command = Twist()
        command.linear.x = 0.0
        command.angular.z = 0.0

        self.cmd_pub.publish(command)


def main(args=None):

    rclpy.init(args=args)

    node = LineFollowing()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_robot()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()