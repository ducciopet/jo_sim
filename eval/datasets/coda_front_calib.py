#!/usr/bin/env python3
"""Copy of a CODa window with the front camera where the images say it is (front_calib_joint.py), not where CODa's calibration file puts it (17-29 px off). Changed: k and p of the two front camera_info, velodyne -> front_camera_depth_optical_frame in /tf_static. Everything else is copied byte by byte, stamps included.
usage (ROS image): coda_front_calib.py <source bag> <new bag> <front_calib.yaml>"""
import sys, yaml, numpy as np, rosbag2_py as rb; from rclpy.serialization import deserialize_message as de, serialize_message as se; from sensor_msgs.msg import CameraInfo; from tf2_msgs.msg import TFMessage
src, out, cal = sys.argv[1:4]; C = yaml.safe_load(open(cal)); fx, fy, cx, cy = C['K']; V = np.array(C['velodyne_T_camera']).reshape(4, 4); e, U = np.linalg.eigh([[V[0,0]-V[1,1]-V[2,2], V[0,1]+V[1,0], V[0,2]+V[2,0], V[2,1]-V[1,2]], [V[0,1]+V[1,0], V[1,1]-V[0,0]-V[2,2], V[1,2]+V[2,1], V[0,2]-V[2,0]], [V[0,2]+V[2,0], V[1,2]+V[2,1], V[2,2]-V[0,0]-V[1,1], V[1,0]-V[0,1]], [V[2,1]-V[1,2], V[0,2]-V[2,0], V[1,0]-V[0,1], V[0,0]+V[1,1]+V[2,2]]]); q = U[:, -1]; cv = rb.ConverterOptions('', '')      # q = x y z w
R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=src, storage_id='mcap'), cv); W = rb.SequentialWriter(); W.open(rb.StorageOptions(uri=out, storage_id='mcap'), cv); n = {}; ch = {}
for t in R.get_all_topics_and_types(): W.create_topic(t)
while R.has_next():
    k, x, t = R.read_next(); n[k] = n.get(k, 0) + 1
    if k.startswith('/front_camera/') and k.endswith('camera_info'):
        m = de(x, CameraInfo); assert (m.width, m.height) == (960, 540), (m.width, m.height); m.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]; m.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]; x = se(m); ch[k] = ch.get(k, 0) + 1
    elif k == '/tf_static':
        m = de(x, TFMessage)
        for a in m.transforms:
            if a.header.frame_id == 'velodyne' and a.child_frame_id == 'front_camera_depth_optical_frame':
                p, r = a.transform.translation, a.transform.rotation; p.x, p.y, p.z = map(float, V[:3, 3]); r.x, r.y, r.z, r.w = map(float, q); ch[k] = ch.get(k, 0) + 1
        x = se(m)
    W.write(k, x, t)
del W
assert ch.get('/tf_static') == 1 and len(ch) == 3, ch; print(out.split('/')[-1], 'messages', sum(n.values()), 'changed', ch)
