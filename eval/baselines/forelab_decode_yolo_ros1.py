#!/usr/bin/env python3
"""ForeLab (18/12/2026) online input adapter for Xu et al. WITH YOLO (ROS1): make_input_yolo.py's offline treatment done
while the bag plays (the precomputed raw bag would be ~27 GB per sequence): forelab_decode_ros1.py's decoders, then
  color: resized to the depth size 848x480 by area average (cv2.INTER_AREA = PIL BOX for this down-scale), rgb8;
  depth: published raw AND re-projected into the resized color camera (make_input_yolo.align with the ForeLab K, as in
         make_input_yolo_forelab.py) on /camera/aligned_depth_to_color/image_raw, frame front_camera_color_optical_frame.
Header copied unchanged. Input adapter only; no change to the method."""
import numpy as np
import cv2
import rospy
from sensor_msgs.msg import CompressedImage, Image
# make_input_yolo.py constants and align() copied verbatim (the container has no rosbags to import that module), ForeLab K
DEPTH_K = (429.231, 429.231, 426.297, 238.983)        # ForeLab depth camera_info, 848x480
COLOR_K = (644.531, 643.607, 647.415, 361.886)        # ForeLab color camera_info, 1280x720
W, H = 848, 480
SX, SY = W / 1280.0, H / 720.0
COLOR_K_RS = (COLOR_K[0] * SX, COLOR_K[1] * SY, COLOR_K[2] * SX, COLOR_K[3] * SY)
DEPTH_TO_COLOR = np.array([-0.059, 0.0, 0.0])          # ForeLab tf_static: color at -0.0591 m along link y
DEPTH, COLOR = '/front_camera/camera/depth/image_rect_raw', '/front_camera/camera/color/image_raw'


def align(depth):
    fx, fy, cx, cy = DEPTH_K
    v, u = np.nonzero(depth)
    z = depth[v, u].astype(np.float64) / 1000.0
    p = np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z], axis=1) + DEPTH_TO_COLOR
    fx, fy, cx, cy = COLOR_K_RS
    uc = np.round(p[:, 0] * fx / p[:, 2] + cx).astype(int)
    vc = np.round(p[:, 1] * fy / p[:, 2] + cy).astype(int)
    ok = (p[:, 2] > 0) & (uc >= 0) & (uc < W) & (vc >= 0) & (vc < H)
    uc, vc, zz = uc[ok], vc[ok], np.round(p[ok, 2] * 1000.0).astype(np.uint16)
    out = np.zeros((H, W), np.uint16)
    order = np.argsort(-zz.astype(np.int64))  # far first, near last: the nearest depth wins
    out[vc[order], uc[order]] = zz[order]
    return out

def to_image(header, arr, enc, frame_id=None):
    m = Image()
    m.header.seq, m.header.stamp = header.seq, header.stamp
    m.header.frame_id = frame_id or header.frame_id
    m.height, m.width = arr.shape[:2]
    m.encoding = enc
    m.is_bigendian = 0
    m.step = arr.strides[0]
    m.data = arr.tobytes()
    return m


def main():
    rospy.init_node('forelab_decode_yolo')
    pc = rospy.Publisher(COLOR, Image, queue_size=10)
    pd = rospy.Publisher(DEPTH, Image, queue_size=10)
    pa = rospy.Publisher('/camera/aligned_depth_to_color/image_raw', Image, queue_size=10)

    def on_color(msg):
        im = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if im is not None:
            im = cv2.resize(im[:, :, ::-1], (W, H), interpolation=cv2.INTER_AREA)
            pc.publish(to_image(msg.header, np.ascontiguousarray(im), 'rgb8'))

    def on_depth(msg):
        im = cv2.imdecode(np.frombuffer(msg.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        if im is not None:
            d = np.ascontiguousarray(im.astype(np.uint16))
            pd.publish(to_image(msg.header, d, '16UC1'))
            pa.publish(to_image(msg.header, align(d), '16UC1', 'front_camera_color_optical_frame'))

    rospy.Subscriber(COLOR + '/compressed', CompressedImage, on_color, queue_size=10)
    rospy.Subscriber(DEPTH + '/compressedDepth', CompressedImage, on_depth, queue_size=10)
    rospy.spin()


if __name__ == '__main__':
    main()
