#!/usr/bin/env python3
"""Nested output boxes in SINS runs (question of the user, 2/12): per frame of /sins/tracker/tracks, every pair of published boxes
whose footprints (oriented, from centre/yaw/size) overlap with IoV = |A∩B| / min(|A|,|B|) above 0.5 and 0.9. Reports, per run:
frames, boxes, frames with a nested pair, boxes inside another, and each pair's (state, class, area) of inner and outer box.
usage: nested_boxes.py <run_bag> <out.json>   (read-only on existing paper-v2 runs)"""
import sys, json, math
import rosbag2_py
from rclpy.serialization import deserialize_message
from vision_msgs.msg import Detection3DArray
def area(P): return 0.5*abs(sum(P[i][0]*P[(i+1)%len(P)][1]-P[(i+1)%len(P)][0]*P[i][1] for i in range(len(P)))) if len(P) > 2 else 0.0
def clip(S, C):   # Sutherland-Hodgman, both convex and counter-clockwise
    out = S
    for i in range(len(C)):
        a, b = C[i], C[(i+1) % len(C)]; inp = out; out = []
        if not inp: break
        side = lambda p: (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])
        for j in range(len(inp)):
            p, q = inp[j], inp[(j+1) % len(inp)]; sp, sq = side(p), side(q)
            if sp >= 0: out.append(p)
            if (sp >= 0) != (sq >= 0):
                t = sp / (sp - sq); out.append((p[0]+t*(q[0]-p[0]), p[1]+t*(q[1]-p[1])))
    return out
def poly(b):
    q = b.center.orientation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw); hx, hy = b.size.x/2, b.size.y/2; x, y = b.center.position.x, b.center.position.y
    return [(x+c*sx*hx-s*sy*hy, y+s*sx*hx+c*sy*hy) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]   # counter-clockwise
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/sins/tracker/tracks']))
fr = nb = f5 = f9 = 0; inner5 = set(); inner9 = set(); pairs = []
while r.has_next():
    _, d, t = r.read_next(); m = deserialize_message(d, Detection3DArray)   # (topic, data, stamp)
    B = []
    for x in m.detections:
        st = x.results[0].hypothesis.class_id if x.results else ''
        cl = x.results[1].hypothesis.class_id if len(x.results) > 1 else ''
        p = poly(x.bbox)
        A = area(p)
        if A > 1e-4: B.append((x.id, st, cl, p, x.bbox.size.z, x.bbox.center.position.z, A, (round(x.bbox.center.position.x, 2), round(x.bbox.center.position.y, 2))))
    fr += 1; nb += len(B); h5 = h9 = False
    for i in range(len(B)):
        for j in range(i+1, len(B)):
            a, b = B[i], B[j]
            if (a[3][0][0]-b[3][0][0])**2 + (a[3][0][1]-b[3][0][1])**2 > 400: continue
            inter = area(clip(a[3], b[3])); iov = inter / min(a[6], b[6])
            if iov <= 0.5: continue
            inn, out = (a, b) if a[6] <= b[6] else (b, a)
            h5 = True; inner5.add((t, inn[0]))
            if iov > 0.9: h9 = True; inner9.add((t, inn[0]))
            pairs.append(dict(t=t, stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec, in_xy=inn[7], out_xy=out[7], iov=round(iov, 3), in_state=inn[1], in_cls=inn[2], in_area=round(inn[6], 2),
                              out_state=out[1], out_cls=out[2], out_area=round(out[6], 2), in_id=inn[0], out_id=out[0],
                              in_top=round(inn[5]+inn[4]/2, 2), out_top=round(out[5]+out[4]/2, 2)))
    f5 += h5; f9 += h9
json.dump(dict(bag=sys.argv[1], frames=fr, boxes=nb, frames_iov05=f5, frames_iov09=f9, inner_iov05=len(inner5), inner_iov09=len(inner9),
               pairs=pairs), open(sys.argv[2], 'w'))
print(sys.argv[1].split('/')[-1], fr, nb, f5, f9, len(inner5), len(inner9))
