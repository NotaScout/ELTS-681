#!/usr/bin/env python3
"""
tag_center.py - center and align the TurtleBot3 on an AprilTag.

Gestures:
    Fist       = Enable AprilTag alignment
    Open palm  = Disable AprilTag alignment and enable line following

Original proportional alignment controller preserved.
"""

import math

import numpy as np
import rclpy

from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class TagCenterer(Node):

    def __init__(self):
        super().__init__('tag_centerer')

        # ---------- Original parameters ----------

        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('camera_info_topic', '/video_frames/camera_info')
        self.declare_parameter('tag_id', -1)
        self.declare_parameter('align', False)
        self.declare_parameter('lost_timeout', 0.5)
        self.declare_parameter('search_speed', 0.0)

        # Center-only mode
        self.declare_parameter('k_ang', 1.0)
        self.declare_parameter('max_ang', 0.5)
        self.declare_parameter('tol', 0.03)

        # Align mode
        self.declare_parameter('camera_frame', '')
        self.declare_parameter('tag_frame', '')
        self.declare_parameter('stand_off', .80)
        self.declare_parameter('max_lin', 0.10)
        self.declare_parameter('pos_tol', 0.04)
        self.declare_parameter('yaw_tol', 0.08)
        self.declare_parameter('smoothing', 0.5)

        self.declare_parameter('aligned_topic', '/tag_aligned')

        self.declare_parameter('approach', True)
        self.declare_parameter('tag_size', 0.16)

        # ---------- Read parameters ----------

        p = self.get_parameter

        self.tag_id = p('tag_id').value
        self.align = p('align').value
        self.lost_timeout = p('lost_timeout').value
        self.search_speed = p('search_speed').value

        self.k_ang = p('k_ang').value
        self.max_ang = p('max_ang').value
        self.tol = p('tol').value

        self.camera_frame_param = p('camera_frame').value
        self.tag_frame_param = p('tag_frame').value

        self.d = p('stand_off').value
        self.max_lin = p('max_lin').value
        self.pos_tol = p('pos_tol').value
        self.yaw_tol = p('yaw_tol').value
        self.smoothing = p('smoothing').value

        self.approach = p('approach').value
        self.tag_size = p('tag_size').value

        # ---------- Original controller gains ----------

        self.k_lin = 0.5
        self.approach_cone = 0.2

        self.k_rho = 0.5
        self.k_alpha = 1.2
        self.k_beta = -0.4

        # ---------- Controller state ----------

        self.aligned = False
        self.done = False
        self.filt = None
        self.working_tag_frame = None

        self.last_seen = self.get_clock().now()

        # Gesture control: inactive until fist is detected.
        self.tag_mode_active = False

        # Prevent repeatedly publishing the same alignment state.
        self._published_aligned = False

        # ---------- Camera information ----------

        self.fx = None
        self.cx = None

        # ---------- TF ----------

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self
        )

        # ---------- Publishers ----------

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.aligned_pub = self.create_publisher(
            Bool,
            p('aligned_topic').value,
            10
        )

        self.line_enable_pub = self.create_publisher(
            Bool,
            '/line_following_enabled',
            10
        )

        # ---------- Subscribers ----------

        self.create_subscription(
            CameraInfo,
            p('camera_info_topic').value,
            self.info_cb,
            qos_profile_sensor_data
        )

        self.create_subscription(
            AprilTagDetectionArray,
            p('detections_topic').value,
            self.detections_cb,
            qos_profile_sensor_data
        )

        self.create_subscription(
            String,
            '/robot_functions',
            self.gesture_cb,
            10
        )

        # ---------- Watchdog ----------

        self.create_timer(0.1, self.watchdog)

        self.get_logger().info(
            f"Tag centerer ready (mode: "
            f"{'align' if self.align else 'center only'})."
        )

        self.get_logger().info(
            "Waiting for gesture: Fist = tag alignment, "
            "Open palm = line following."
        )

    # ==================================================
    # GESTURE CONTROL
    # ==================================================

    def gesture_cb(self, msg):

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

        # Open palm: disable tag alignment and enable line following.
        if gesture in open_palm:

            self.line_enable_pub.publish(
                Bool(data=True)
            )

            if self.tag_mode_active:

                self.tag_mode_active = False

                self.stop()
                self.publish_aligned(False)

                self.get_logger().info(
                    'TAG ALIGNMENT DISABLED - LINE FOLLOWING ENABLED'
                )

        # Fist: disable line following and enable tag alignment.
        elif gesture in fist:

            self.line_enable_pub.publish(
                Bool(data=False)
            )

            if not self.tag_mode_active:

                self.tag_mode_active = True

                # Reset alignment state for a fresh approach.
                self.done = False
                self.aligned = False
                self.filt = None
                self.working_tag_frame = None

                self.last_seen = self.get_clock().now()

                self.stop()
                self.publish_aligned(False)

                self.get_logger().info(
                    'TAG ALIGNMENT ENABLED - LINE FOLLOWING DISABLED'
                )

    # ==================================================
    # ALIGNMENT STATUS
    # ==================================================

    def publish_aligned(self, state):

        if state == self._published_aligned:
            return

        self._published_aligned = state

        self.aligned_pub.publish(
            Bool(data=bool(state))
        )

        if state:
            self.get_logger().info('APRILTAG ALIGNED')
        else:
            self.get_logger().info('APRILTAG NOT ALIGNED')

    # ==================================================
    # CAMERA INFORMATION
    # ==================================================

    def info_cb(self, msg):

        if msg.k[0] > 0:
            self.fx = msg.k[0]
            self.cx = msg.k[2]

    # ==================================================
    # APRILTAG DETECTIONS
    # ==================================================

    def detections_cb(self, msg):

        # Do absolutely nothing when tag alignment is disabled.
        if not self.tag_mode_active:
            return

        det = None

        for d in msg.detections:

            if self.tag_id < 0 or d.id == self.tag_id:
                det = d
                break

        if det is None:
            return

        if self.align:
            self.align_step(msg, det)
        else:
            self.center_step(det)

    # ==================================================
    # CENTER-ONLY MODE
    # ==================================================

    def center_step(self, det):

        if self.fx is None:
            self.get_logger().warn(
                'No valid camera_info yet (fx = 0?)',
                throttle_duration_sec=2.0
            )
            return

        self.last_seen = self.get_clock().now()

        # Positive = tag is to the right of image center.
        error = math.atan2(
            det.centre.x - self.cx,
            self.fx
        )

        centered = abs(error) <= self.tol

        # Estimate distance using apparent tag size.
        pts = [(c.x, c.y) for c in det.corners]

        side_px = sum(
            math.dist(pts[i], pts[(i + 1) % 4])
            for i in range(4)
        ) / 4.0

        dist = (
            self.fx * self.tag_size / side_px
            if side_px > 1
            else None
        )

        cmd = Twist()

        if not centered:

            w = -self.k_ang * error

            cmd.angular.z = max(
                -self.max_ang,
                min(self.max_ang, w)
            )

        # Drive forward only while roughly centered.
        if self.approach and dist is not None:

            if abs(error) < self.approach_cone:

                gap = dist - self.d

                if gap > self.pos_tol:
                    cmd.linear.x = min(
                        self.max_lin,
                        self.k_lin * gap
                    )

        self.cmd_pub.publish(cmd)

        at_distance = (
            not self.approach or
            (
                dist is not None and
                dist <= self.d + self.pos_tol
            )
        )

        self.aligned = centered and at_distance

        self.publish_aligned(self.aligned)

        self.get_logger().info(
            f'tag {det.id}: error={math.degrees(error):+.1f} deg'
            + (f' dist~{dist:.2f} m' if dist is not None else '')
            + (' -> ALIGNED' if self.aligned else ''),
            throttle_duration_sec=0.5
        )

    # ==================================================
    # FULL ALIGNMENT MODE
    # ==================================================

    def align_step(self, msg, det):

        camera_frame = (
            self.camera_frame_param or
            msg.header.frame_id
        )

        tf = self.lookup_tag_pose(camera_frame, det)

        if tf is None:
            return

        t = tf.transform.translation
        q = tf.transform.rotation

        # Tag normal: third column of rotation matrix.
        nx = 2 * (q.x * q.z + q.w * q.y)
        nz = 1 - 2 * (q.x * q.x + q.y * q.y)

        if nz > 0:
            nx, nz = -nx, -nz

        if math.hypot(nx, nz) < 0.2:
            return

        self.last_seen = self.get_clock().now()

        new = np.array([t.x, t.z, nx, nz])

        a = self.smoothing

        self.filt = (
            new
            if self.filt is None
            else a * new + (1 - a) * self.filt
        )

        # Original proportional alignment controller.
        self.align_control(*self.filt)

    # ==================================================
    # TF LOOKUP
    # ==================================================

    def lookup_tag_pose(self, camera_frame, det):

        if self.tag_frame_param:

            candidates = [self.tag_frame_param]

        elif self.working_tag_frame:

            candidates = [self.working_tag_frame]

        else:

            fam = str(det.family)

            candidates = [
                f'{fam}:{det.id}',
                f'tag{fam}:{det.id}'
            ]

        last_err = None

        for frame in candidates:

            try:

                tf = self.tf_buffer.lookup_transform(
                    camera_frame,
                    frame,
                    Time(),
                    timeout=Duration(seconds=0.05)
                )

                self.working_tag_frame = frame

                return tf

            except TransformException as e:
                last_err = e

        self.get_logger().warn(
            f'No TF for tag ({last_err})',
            throttle_duration_sec=2.0
        )

        return None

    # ==================================================
    # ORIGINAL PROPORTIONAL ALIGNMENT CONTROLLER
    # ==================================================

    def align_control(self, tx, tz, nx, nz):

        norm = math.hypot(nx, nz)

        nx, nz = nx / norm, nz / norm

        # Goal point = stand_off meters out from tag along its normal.
        gx = tx + self.d * nx
        gz = tz + self.d * nz

        rho = math.hypot(gx, gz)

        alpha = math.atan2(gx, gz)

        psi = math.atan2(-nx, -nz)

        beta = wrap(psi - alpha)

        if self.done:

            if (
                rho > 2 * self.pos_tol or
                abs(psi) > 2 * self.yaw_tol
            ):
                self.done = False

            else:
                self.stop()
                return

        cmd = Twist()

        if rho < self.pos_tol:

            if abs(psi) < self.yaw_tol:

                self.done = True

                self.get_logger().info('Aligned!')

                self.stop()
                self.publish_aligned(True)

                return

            w_right = 1.2 * psi

        else:

            cmd.linear.x = (
                min(self.max_lin, self.k_rho * rho) *
                max(0.0, math.cos(alpha))
            )

            w_right = (
                self.k_alpha * alpha +
                self.k_beta * beta
            )

        w_right = max(
            -self.max_ang,
            min(self.max_ang, w_right)
        )

        cmd.angular.z = -w_right

        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f'dist={rho:.2f} m '
            f'bearing={math.degrees(alpha):+.0f} deg '
            f'yaw_err={math.degrees(psi):+.0f} deg',
            throttle_duration_sec=0.5
        )

    # ==================================================
    # WATCHDOG
    # ==================================================

    def watchdog(self):

        # Inactive controller must never publish movement commands.
        if not self.tag_mode_active:
            return

        lost_for = (
            self.get_clock().now() - self.last_seen
        ).nanoseconds / 1e9

        lost = lost_for > self.lost_timeout

        if lost:

            self.filt = None

            cmd = Twist()

            if not self.done:
                cmd.angular.z = self.search_speed

            self.cmd_pub.publish(cmd)

            self.publish_aligned(False)

        # Center-only mode uses centered + distance.
        # Full alignment mode uses the original done state.
        aligned = (
            not lost and
            (self.done if self.align else self.aligned)
        )

        self.publish_aligned(aligned)

    # ==================================================
    # STOP
    # ==================================================

    def stop(self):

        self.cmd_pub.publish(Twist())


def main():

    rclpy.init()

    node = TagCenterer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()