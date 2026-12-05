#!/usr/bin/env python3
"""
tag_center.py - center the TurtleBot3 on an AprilTag.

  align:=false (default)  rotate in place until the tag is centered in the image
  align:=true             drive to a spot `stand_off` meters in front of the tag,
                          facing it squarely (uses the tag pose from TF)

Subscribes: /detections (apriltag_msgs/AprilTagDetectionArray),
            /video_frames/camera_info (sensor_msgs/CameraInfo), TF
Publishes:  /cmd_vel (geometry_msgs/Twist)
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
from tf2_ros import Buffer, TransformException, TransformListener
from std_msgs.msg import Bool

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class TagCenterer(Node):
    def __init__(self):
        super().__init__('tag_centerer')

        # ---------- parameters ----------
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('camera_info_topic', '/video_frames/camera_info')
        self.declare_parameter('tag_id', -1)          # -1 = any tag
        self.declare_parameter('align', False)        # False = rotate only, True = full alignment
        self.declare_parameter('lost_timeout', 0.5)   # s without a tag -> stop
        self.declare_parameter('search_speed', 0.0)   # rad/s spin when lost (0 = just stop)
        # center-only mode
        self.declare_parameter('k_ang', 1.0)
        self.declare_parameter('max_ang', 0.5)        # rad/s (used in both modes)
        self.declare_parameter('tol', 0.03)           # rad, "centered"
        # align mode
        self.declare_parameter('camera_frame', '')    # '' = take from detections header
        self.declare_parameter('tag_frame', '')       # '' = auto-detect (e.g. tag36h11:0)
        self.declare_parameter('stand_off', 0.40)     # final camera-to-tag distance (m)
        self.declare_parameter('max_lin', 0.10)       # m/s
        self.declare_parameter('pos_tol', 0.04)       # m
        self.declare_parameter('yaw_tol', 0.08)       # rad
        self.declare_parameter('smoothing', 0.5)      # 0..1 (lower = smoother, laggier)

        self.declare_parameter('aligned_topic', '/tag_aligned')

        self.declare_parameter('approach', True)    # drive closer after centering
        self.declare_parameter('tag_size', 0.16)    # meters, black outer square (same as apriltag_node's size)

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

        self.aligned = False   # used by center-only mode
        self.aligned_pub = self.create_publisher(Bool, p('aligned_topic').value, 10)

        self.approach = p('approach').value
        self.tag_size = p('tag_size').value
        self.k_lin = 0.5
        self.approach_cone = 0.2   # rad: only drive forward when the tag is within ~11 deg of center

        self.k_rho, self.k_alpha, self.k_beta = 0.5, 1.2, -0.4   # align-mode gains

        # camera intrinsics (center-only mode)
        self.fx = None
        self.cx = None

        # align-mode state
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.filt = None
        self.done = False
        self.working_tag_frame = None

        self.last_seen = self.get_clock().now()

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(CameraInfo, p('camera_info_topic').value,
                                 self.info_cb, qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, p('detections_topic').value,
                                 self.detections_cb, qos_profile_sensor_data)
        self.create_timer(0.1, self.watchdog)
        self.get_logger().info(f"Tag centerer ready (mode: {'align' if self.align else 'center only'}).")

    # ------------------------------------------------------------------
    def info_cb(self, msg):
        if msg.k[0] > 0:
            self.fx = msg.k[0]
            self.cx = msg.k[2]

    def detections_cb(self, msg):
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

    # ================== center-only mode (rotate in place) ==================
    def center_step(self, det):
        if self.fx is None:
            self.get_logger().warn('No valid camera_info yet (fx = 0?)', throttle_duration_sec=2.0)
            return
        self.last_seen = self.get_clock().now()

        # + = tag is to the right of the image centre
        error = math.atan2(det.centre.x - self.cx, self.fx)
        centered = abs(error) <= self.tol

        # estimate distance from the tag's apparent size (average side length in pixels)
        pts = [(c.x, c.y) for c in det.corners]
        side_px = sum(math.dist(pts[i], pts[(i + 1) % 4]) for i in range(4)) / 4.0
        dist = self.fx * self.tag_size / side_px if side_px > 1 else None

        cmd = Twist()
        if not centered:
            w = -self.k_ang * error
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, w))

        # drive forward only while the tag is roughly centered, until we reach stand_off
        if self.approach and dist is not None and abs(error) < self.approach_cone:
            gap = dist - self.d
            if gap > self.pos_tol:
                cmd.linear.x = min(self.max_lin, self.k_lin * gap)
        self.cmd_pub.publish(cmd)

        at_distance = (not self.approach) or (dist is not None and dist <= self.d + self.pos_tol)
        self.aligned = centered and at_distance   # this is what gets published on /tag_aligned

        self.get_logger().info(
            f'tag {det.id}: error={math.degrees(error):+.1f} deg'
            + (f'  dist~{dist:.2f} m' if dist is not None else '')
            + ('  -> ALIGNED' if self.aligned else ''),
            throttle_duration_sec=0.5)

    # ================== align mode (drive in front of the tag) ==================
    def align_step(self, msg, det):
        camera_frame = self.camera_frame_param or msg.header.frame_id
        tf = self.lookup_tag_pose(camera_frame, det)
        if tf is None:
            return

        t = tf.transform.translation          # camera frame: x right, y down, z forward
        q = tf.transform.rotation
        # tag normal = third column of the tag's rotation matrix
        nx = 2 * (q.x * q.z + q.w * q.y)
        nz = 1 - 2 * (q.x * q.x + q.y * q.y)
        if nz > 0:                            # make the normal point toward the camera
            nx, nz = -nx, -nz
        if math.hypot(nx, nz) < 0.2:          # tag lying flat / bad pose
            return

        self.last_seen = self.get_clock().now()

        new = np.array([t.x, t.z, nx, nz])
        a = self.smoothing
        self.filt = new if self.filt is None else a * new + (1 - a) * self.filt
        self.align_control(*self.filt)

    def lookup_tag_pose(self, camera_frame, det):
        if self.tag_frame_param:
            candidates = [self.tag_frame_param]
        elif self.working_tag_frame:
            candidates = [self.working_tag_frame]
        else:
            fam = str(det.family)
            candidates = [f'{fam}:{det.id}', f'tag{fam}:{det.id}']
        last_err = None
        for frame in candidates:
            try:
                tf = self.tf_buffer.lookup_transform(camera_frame, frame, Time(),
                                                     timeout=Duration(seconds=0.05))
                self.working_tag_frame = frame
                return tf
            except TransformException as e:
                last_err = e
        self.get_logger().warn(f'No TF for tag ({last_err})', throttle_duration_sec=2.0)
        return None

    def align_control(self, tx, tz, nx, nz):
        norm = math.hypot(nx, nz)
        nx, nz = nx / norm, nz / norm

        # goal point = stand_off meters out from the tag along its normal
        gx, gz = tx + self.d * nx, tz + self.d * nz
        rho = math.hypot(gx, gz)          # distance to goal point
        alpha = math.atan2(gx, gz)        # bearing to goal (+ = right)
        psi = math.atan2(-nx, -nz)        # turn needed to face the tag squarely (+ = right)
        beta = wrap(psi - alpha)

        if self.done:
            if rho > 2 * self.pos_tol or abs(psi) > 2 * self.yaw_tol:
                self.done = False         # tag moved -> go again
            else:
                self.stop()
                return

        cmd = Twist()
        if rho < self.pos_tol:
            if abs(psi) < self.yaw_tol:
                self.done = True
                self.get_logger().info('Aligned!')
                self.stop()
                return
            w_right = 1.2 * psi           # right spot, just rotate to face the tag
        else:
            cmd.linear.x = min(self.max_lin, self.k_rho * rho) * max(0.0, math.cos(alpha))
            w_right = self.k_alpha * alpha + self.k_beta * beta

        w_right = max(-self.max_ang, min(self.max_ang, w_right))
        cmd.angular.z = -w_right          # ROS: + angular.z = counter-clockwise (left)
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f'dist={rho:.2f} m  bearing={math.degrees(alpha):+.0f} deg  '
            f'yaw_err={math.degrees(psi):+.0f} deg', throttle_duration_sec=0.5)

    # ------------------------------------------------------------------
    def watchdog(self):
        """10 Hz: stop/search if the tag is lost, and publish the aligned flag."""
        lost_for = (self.get_clock().now() - self.last_seen).nanoseconds / 1e9
        lost = lost_for > self.lost_timeout

        if lost:
            self.filt = None
            cmd = Twist()
            if not self.done:
                cmd.angular.z = self.search_speed
            self.cmd_pub.publish(cmd)

        # center-only mode uses "tag is centered"; align mode uses "reached the spot and faces the tag"
        aligned = (not lost) and (self.done if self.align else self.aligned)
        if aligned:
            self.aligned_pub.publish(Bool(data=True))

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
        rclpy.shutdown()


if __name__ == '__main__':
    main()