#!/usr/bin/env python3
"""
realsense_bag_adapter.py
─────────────────────────────────────────────────────────────────────────────
Input adapter for bags recorded with fewer RealSense streams than
sins expects (e.g. bags/bags_benchmark, 2026-05-19: raw color,
raw unaligned depth, no extrinsics topic). Publishes, per camera, the two
streams that can be derived exactly from what the bag already contains:

  /<cam>/camera/extrinsics/depth_to_color      realsense2_camera_msgs/Extrinsics
      from the bag's own static TF (color_optical <- depth_optical), latched.
      Verified identical (1e-6) to the driver's message on
      bags/20260910_124939_validation_lab, which has both.
  /<cam>/camera/color/image_raw/compressed     sensor_msgs/CompressedImage
      JPEG re-encoding of the raw color stream (v2's YOLO nodes only read
      the compressed transport).

  /<cam>/camera/depth/color/points               sensor_msgs/PointCloud2
      deprojection of the raw depth image with the depth camera's own
      intrinsics, in <cam>_depth_optical_frame, invalid (0) pixels dropped:
      the same thing the RealSense "pointcloud" filter publishes, minus color.
      (depth_image_proc's point_cloud_xyz_node would do the same, but its lazy
      subscription never triggers under rmw_cyclonedds in this container.)

This is an I/O adapter only: no data is invented, every output is a lossless
(extrinsics) or near-lossless (JPEG q=95) re-encoding of bag content.
"""

import time
from collections import deque

import cv2
import numpy as np
import rclpy
import rclpy.clock
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2, PointField
from realsense2_camera_msgs.msg import Extrinsics
from tf2_ros import Buffer, TransformListener


def quat_to_rot(x, y, z, w):
    # scipy is unusable in the container (system scipy built for numpy 1.x)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class RealsenseBagAdapter(Node):
    def __init__(self):
        super().__init__('realsense_bag_adapter')
        self.cameras = list(self.declare_parameter('camera_names', ['front_camera']).value)
        self.jpeg_quality = int(self.declare_parameter('jpeg_quality', 95).value)
        self.depth_scale = float(self.declare_parameter('depth_scale', 1000.0).value)  # raw units per meter (RealSense: mm)
        # deproject every s-th pixel in u and v (as the RealSense decimation filter, magnitude s): 1 = every pixel
        self.cloud_stride = max(1, int(self.declare_parameter('cloud_stride', 1).value))
        # per camera, 'cam:s,cam:s' (25/12). stereo_depth_node computes the depth at half size and repeats every value 2x2, so
        # stride 2 drops copies only: a cloud of ~10 MB, larger than the receive buffer and partly lost, becomes ~2.7 MB
        self.cloud_strides = {k: max(1, int(v)) for k, v in (x.split(':') for x in
                              str(self.declare_parameter('cloud_strides', '').value).split(',') if x)}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.extr_pubs = {}
        self.extr_done = set()
        self.img_pubs = {}
        self.cloud_pubs = {}
        self.depth_K = {}
        # hold_depth (25/12): depth images that arrive before the camera_info wait for it instead of being lost. false = as in the paper runs
        self.hold_depth = bool(self.declare_parameter('hold_depth', False).value)
        self.held = {}
        # publish_cloud (25/12): false when SINS reads the depth image itself (preprocessing depth_from_image)
        self.publish_cloud = bool(self.declare_parameter('publish_cloud', True).value)
        for cam in self.cameras:
            self.extr_pubs[cam] = self.create_publisher(
                Extrinsics, f'/{cam}/camera/extrinsics/depth_to_color', latched)
            self.img_pubs[cam] = self.create_publisher(
                CompressedImage, f'/{cam}/camera/color/image_raw/compressed', 10)
            self.create_subscription(
                Image, f'/{cam}/camera/color/image_raw',
                lambda msg, cam=cam: self.on_color(cam, msg), 10)
            self.cloud_pubs[cam] = self.create_publisher(
                PointCloud2, f'/{cam}/camera/depth/color/points', 10)
            self.create_subscription(
                CameraInfo, f'/{cam}/camera/depth/camera_info',
                lambda msg, cam=cam: self.on_depth_info(cam, msg), 10)
            if not self.publish_cloud:
                continue
            self.create_subscription(
                Image, f'/{cam}/camera/depth/image_rect_raw',
                lambda msg, cam=cam: self.on_depth(cam, msg), 10)
        # cloud_delay_ms (31/12, tests only): every cloud is published this much later, stamp unchanged. 0 = at once
        self.cloud_delay = float(self.declare_parameter('cloud_delay_ms', 0.0).value) / 1e3
        self.late = deque()
        if self.cloud_delay > 0:
            self.late_timer = self.create_timer(0.004, self.publish_late, clock=rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME))
        self.create_timer(0.5, self.publish_extrinsics)

    def publish_late(self):
        while self.late and time.monotonic() >= self.late[0][0]:
            _, cam, out = self.late.popleft()
            self.cloud_pubs[cam].publish(out)

    def publish_extrinsics(self):
        for cam in self.cameras:
            if cam in self.extr_done:
                continue
            try:
                tf = self.tf_buffer.lookup_transform(
                    f'{cam}_color_optical_frame', f'{cam}_depth_optical_frame', rclpy.time.Time())
            except Exception:
                continue
            q = tf.transform.rotation
            t = tf.transform.translation
            R = quat_to_rot(q.x, q.y, q.z, q.w)
            msg = Extrinsics()
            msg.rotation = R.flatten(order='F').tolist()  # rs2_extrinsics: column-major
            msg.translation = [t.x, t.y, t.z]
            self.extr_pubs[cam].publish(msg)
            self.extr_done.add(cam)
            self.get_logger().info(f'[{cam}] depth_to_color extrinsics published from TF: t={np.round(msg.translation, 4)}')

    def on_color(self, cam, msg):
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif msg.encoding != 'bgr8':
            self.get_logger().error(f'unsupported color encoding {msg.encoding}', throttle_duration_sec=5.0)
            return
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = 'bgr8; jpeg compressed bgr8'
        out.data = buf.tobytes()
        self.img_pubs[cam].publish(out)


    def on_depth_info(self, cam, msg):
        self.depth_K[cam] = np.array(msg.k).reshape(3, 3)
        for m in self.held.pop(cam, []):
            self.on_depth(cam, m)

    def on_depth(self, cam, msg):
        K = self.depth_K.get(cam)
        if K is None:
            if self.hold_depth:
                self.held[cam] = self.held.get(cam, [])[-4:] + [msg]
            return
        if msg.encoding not in ('16UC1', 'mono16'):
            self.get_logger().error(f'unsupported depth encoding {msg.encoding}', throttle_duration_sec=5.0)
            return
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        st = self.cloud_strides.get(cam, self.cloud_stride)
        if st > 1:
            d = d[::st, ::st]
        v, u = np.nonzero(d)
        z = d[v, u].astype(np.float32) / self.depth_scale
        v, u = v * st, u * st                      # back to full-resolution pixel coordinates
        x = (u.astype(np.float32) - K[0, 2]) * z / K[0, 0]
        y = (v.astype(np.float32) - K[1, 2]) * z / K[1, 1]
        pts = np.stack([x, y, z], axis=1).astype(np.float32)
        out = PointCloud2()
        out.header = msg.header
        out.height, out.width = 1, len(pts)
        out.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate('xyz')]
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = 12 * len(pts)
        out.is_dense = True
        out.data = pts.tobytes()
        if self.cloud_delay > 0:
            self.late.append((time.monotonic() + self.cloud_delay, cam, out))
        else:
            self.cloud_pubs[cam].publish(out)


def main():
    rclpy.init()
    rclpy.spin(RealsenseBagAdapter())


if __name__ == '__main__':
    main()
