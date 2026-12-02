"""Any track of a movable class leaving the camera FOV (KITTI cam2): how long it survives after the exit.
No GT (KITTI labels exist only inside the image). Still = track centre moves < 2.5 m over its life.
usage: fovexit_all.py <run_bag>  -> one JSON line"""
import rosbag2_py, sys, json, math, collections
from rclpy.serialization import deserialize_message
from vision_msgs.msg import Detection3DArray
from nav_msgs.msg import Odometry
HALF = math.radians(40.7)
GROUP = {'car': 'vehicle', 'truck': 'vehicle', 'bus': 'vehicle', 'person': 'person', 'pedestrian': 'person',
         'bicycle': 'cyclist', 'cyclist': 'cyclist', 'motorcycle': 'cyclist', 'motorbike': 'cyclist'}
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def st(h): return round(h.stamp.sec + h.stamp.nanosec*1e-9, 3)
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
ego = {}; trk = collections.defaultdict(dict)
while r.has_next():
    t, d, _ = r.read_next()
    if t == '/odometry/filtered':
        m = deserialize_message(d, Odometry); p = m.pose.pose; ego[st(m.header)] = (p.position.x, p.position.y, yaw(p.orientation))
    elif t == '/sins/tracker/tracks':
        m = deserialize_message(d, Detection3DArray); s = st(m.header)
        for x in m.detections:
            cls = x.results[1].hypothesis.class_id if len(x.results) > 1 else ''
            trk[x.id][s] = (x.bbox.center.position.x, x.bbox.center.position.y, cls)
stamps = sorted(ego)
def egoat(s):
    if s in ego: return ego[s]
    import bisect; i = min(bisect.bisect_left(stamps, s), len(stamps)-1); return ego[stamps[i]]
def rel(s, x, y):
    ex, ey, yw = egoat(s); dx, dy = x-ex, y-ey
    lx = math.cos(yw)*dx + math.sin(yw)*dy; ly = -math.sin(yw)*dx + math.cos(yw)*dy
    return math.hypot(lx, ly), (lx > 0 and abs(math.atan2(ly, lx)) < HALF)
events = []
for tid, h in trk.items():
    ss = sorted(h)
    cl = collections.Counter(GROUP[h[s][2]] for s in ss if h[s][2] in GROUP)
    if not cl: continue
    grp = cl.most_common(1)[0][0]
    xs = [h[s][0] for s in ss]; ys = [h[s][1] for s in ss]
    still = max(xs)-min(xs) < 2.5 and max(ys)-min(ys) < 2.5
    inf = [s for s in ss if rel(s, h[s][0], h[s][1])[1]]
    if not inf: continue
    s_in = inf[-1]; x0, y0 = h[s_in][0], h[s_in][1]
    later = [s for s in ss if s > s_in]
    if not later: 
        # track ended while inside: no exit event
        continue
    s_exit = later[0]
    s_last = ss[-1]
    # censor: sequence end; for a still object also when its spot is > 40 m away
    s_end = stamps[-1]
    if still:
        s_far = next((s for s in stamps if s > s_exit and rel(s, x0, y0)[0] > 40.0), None)
        if s_far: s_end = min(s_end, s_far)
    else:
        if rel(s_last, h[s_last][0], h[s_last][1])[0] > 40.0: s_end = min(s_end, s_last + 0.25)
    events.append(dict(tid=tid, grp=grp, still=still, alive=round(s_last - s_exit, 2), censor=round(s_end - s_exit, 2),
                       lost=s_last < s_end - 0.25))
print(json.dumps(dict(bag=sys.argv[1], events=events)))
