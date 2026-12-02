"""Parked cars leaving the KITTI camera FOV: when and why their SINS track is lost. Reads one recorded run."""
import rosbag2_py, sys, json, math, collections
from rclpy.serialization import deserialize_message
from vision_msgs.msg import Detection3DArray
from nav_msgs.msg import Odometry
from rosidl_runtime_py.utilities import get_message
OB = get_message('jo_msgs/msg/ObstacleArray')
HALF = math.radians(40.7)            # cam2 half FOV (fx 721, width 1242)
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def st(h): return round(h.stamp.sec + h.stamp.nanosec*1e-9, 3)
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
ego = {}; trk = collections.defaultdict(dict); det = {}; pub = collections.defaultdict(set)
while r.has_next():
    t, d, _ = r.read_next()
    if t == '/odometry/filtered':
        m = deserialize_message(d, Odometry); p = m.pose.pose; ego[st(m.header)] = (p.position.x, p.position.y, yaw(p.orientation))
    elif t == '/sins/tracker/tracks':
        m = deserialize_message(d, Detection3DArray); s = st(m.header)
        for x in m.detections:
            cls = x.results[1].hypothesis.class_id if len(x.results) > 1 else ''
            trk[x.id][s] = (x.bbox.center.position.x, x.bbox.center.position.y, x.bbox.size.x, x.bbox.size.y, cls, x.results[0].hypothesis.class_id)
    elif t == '/sins/dbscan_detector/fused/detections3d':
        m = deserialize_message(d, Detection3DArray)
        det[st(m.header)] = [(x.bbox.center.position.x, x.bbox.center.position.y, x.bbox.size.x, x.bbox.size.y, x.results[0].hypothesis.class_id if x.results else '') for x in m.detections]
    elif t == '/perception/tracked_dynamic_obstacles':
        m = deserialize_message(d, OB)
        for o in m.obstacles: pub['track_%d' % o.track_id].add(st(o.header) if o.header.stamp.sec else st(m.header))
stamps = sorted(ego); es = sorted(det)
def rel(s, x, y):
    ex, ey, yw = ego[s]; dx, dy = x-ex, y-ey
    lx = math.cos(yw)*dx + math.sin(yw)*dy; ly = -math.sin(yw)*dx + math.cos(yw)*dy
    return lx, ly, math.hypot(lx, ly), (lx > 0 and abs(math.atan2(ly, lx)) < HALF)
def near(s, x, y, rad=2.5): return [q for q in det.get(s, []) if math.hypot(q[0]-x, q[1]-y) < rad]
def rsd(a, b): return (abs(a[0]-b[0])/max(a[0], b[0], 0.3) + abs(a[1]-b[1])/max(a[1], b[1], 0.3))/2
events = []
for tid, h in trk.items():
    ss = sorted(h)
    if not any(h[s][4] in ('car', 'truck') for s in ss): continue
    xs = [h[s][0] for s in ss]; ys = [h[s][1] for s in ss]
    if max(xs)-min(xs) > 2.5 or max(ys)-min(ys) > 2.5: continue          # parked: footprint centre moves < 2.5 m
    inf = [s for s in ss if s in ego and rel(s, h[s][0], h[s][1])[3]]
    if not inf: continue
    s_in = inf[-1]; x0, y0 = h[s_in][0], h[s_in][1]
    # first scan after s_in where the object's position is outside the FOV
    later = [s for s in stamps if s > s_in]
    s_exit = next((s for s in later if not rel(s, x0, y0)[3]), None)
    if s_exit is None: continue                                         # never left the FOV before the end
    s_last = ss[-1]; p_last = max([s for s in pub[tid]], default=None)
    # censor: end of sequence, or object beyond 40 m
    s_far = next((s for s in later if rel(s, x0, y0)[2] > 40.0), None)
    s_end = min(x for x in [stamps[-1], s_far] if x is not None)
    alive_after = s_last - s_exit; pub_after = (p_last - s_exit) if p_last else None
    lost = s_last < s_end - 0.25
    ev = dict(tid=tid, exit=s_exit, alive_after=round(alive_after, 2), pub_after=None if pub_after is None else round(pub_after, 2),
              censor_after=round(s_end - s_exit, 2), lost=lost, cls_at_last=h[s_last][4], state_at_last=h[s_last][5],
              cls_at_exit=h[s_exit][4] if s_exit in h else None, range_at_exit=round(rel(s_exit, x0, y0)[2], 1))
    if lost:
        xl, yl = h[s_last][0], h[s_last][1]; sz = (h[s_last][2], h[s_last][3])
        nxt = [s for s in es if s_last < s <= s_last + 1.0]
        dd = [q for s in nxt for q in near(s, xl, yl)]
        ev['dets_near_after'] = len(dd); ev['scans_after'] = len(nxt)
        ev['dets_size_diff_med'] = round(sorted(rsd(sz, q[2:4]) for q in dd)[len(dd)//2], 2) if dd else None
        ev['size_last'] = [round(sz[0], 1), round(sz[1], 1)]
        ev['size_in_fov'] = [round(h[s_in][2], 1), round(h[s_in][3], 1)]
        others = set(o for o, oh in trk.items() if o != tid for s in nxt if s in oh and math.hypot(oh[s][0]-xl, oh[s][1]-yl) < 2.0)
        ev['other_tracks_there'] = sorted(others)
        ev['rel_at_loss'] = [round(v, 1) for v in rel(s_last, xl, yl)[:3]]
    # nearest detection to the in-FOV centre over time after exit: long side, short side
    ts_=[]
    for dt in (0.0,0.5,1.0,1.5,2.0,2.5,3.0):
        sc=[s for s in es if abs(s-(s_exit+dt))<0.051]
        if not sc or s_exit+dt>s_end: ts_.append(None); continue
        q=near(sc[0],x0,y0,3.0)
        if not q: ts_.append(0); continue
        b=min(q,key=lambda q:math.hypot(q[0]-x0,q[1]-y0)); ts_.append(round(max(b[2],b[3]),1))
    frag=[]
    for dt in (-1.0,-0.5,0.0,0.5,1.0,1.5,2.0):
        sc=[s for s in es if abs(s-(s_exit+dt))<0.051]
        if not sc or s_exit+dt>s_end: frag.append(None); continue
        q=near(sc[0],x0,y0,2.5); frag.append([len(q), round(max([max(a[2],a[3]) for a in q],default=0),1), sum(1 for a in q if a[4] not in ('L',''))])
    ev['frag']=frag
    ev['det_long_side_after_exit']=ts_; ev['long_side_in_fov']=round(max(h[s_in][2],h[s_in][3]),1)
    events.append(ev)
print(json.dumps(dict(seq=sys.argv[1], n=len(events), events=events)))
