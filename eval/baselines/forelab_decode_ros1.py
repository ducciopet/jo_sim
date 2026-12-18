#!/usr/bin/env python3
"""ForeLab (15/12/2026) input adapter for the ROS1 baselines (LV-DOT, Xu): the robot bag stores the RealSense streams only
compressed, and the Noetic images have no compressed image_transport plugins. This node decodes them back to the raw
topics the May-lab runs read, as image_transport's own decoders do (and as SINS's ROS2 runs do with `republish`):
  /front_camera/camera/color/image_raw/compressed (JPEG, format 'rgb8; jpeg compressed bgr8') -> .../color/image_raw, rgb8
  /front_camera/camera/depth/image_rect_raw/compressedDepth ('16UC1; compressedDepth png': 12-byte header + PNG)
                                                                  -> .../depth/image_rect_raw, 16UC1 (mm)
Header (stamp, frame_id) copied unchanged. Input adapter only; no change to any method."""
import numpy as np
import cv2
import rospy
from sensor_msgs.msg import CompressedImage, Image


def to_image(header, arr, enc):
    m = Image()
    m.header = header
    m.height, m.width = arr.shape[:2]
    m.encoding = enc
    m.is_bigendian = 0
    m.step = arr.strides[0]
    m.data = arr.tobytes()
    return m


def main():
    rospy.init_node('forelab_decode')
    pc = rospy.Publisher('/front_camera/camera/color/image_raw', Image, queue_size=10)
    pd = rospy.Publisher('/front_camera/camera/depth/image_rect_raw', Image, queue_size=10)

    def on_color(msg):
        im = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if im is not None:
            pc.publish(to_image(msg.header, np.ascontiguousarray(im[:, :, ::-1]), 'rgb8'))

    def on_depth(msg):
        im = cv2.imdecode(np.frombuffer(msg.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        if im is not None:
            pd.publish(to_image(msg.header, np.ascontiguousarray(im.astype(np.uint16)), '16UC1'))

    rospy.Subscriber('/front_camera/camera/color/image_raw/compressed', CompressedImage, on_color, queue_size=10)
    rospy.Subscriber('/front_camera/camera/depth/image_rect_raw/compressedDepth', CompressedImage, on_depth, queue_size=10)
    rospy.spin()


if __name__ == '__main__':
    main()
