#!/usr/bin/env python3
"""Paper A8 extras (laptop request 05/12), on the paper-v2 map campaign (run_map_v2.sh, NAS sins_map_v2/<seq>/map_<variant>).
Pure analysis of the recorded GLIM maps, map_eval.py's functions and numbers unchanged (ghost voxels: person region, --radius 0.8,
body 0.2-1.8 m; static kept vs the no-rejection map 'none').
  1. static kept at --static-dist 0.8 m (structure within 0.8 m of the person's trajectory excluded, instead of 1.5 m), every variant.
  2. frame-wise masking baseline (no rejection inside GLIM): the 'none' run's scans, each one with the points inside the S2
     D + PD boxes published at that scan removed (latest /perception/tracked_dynamic_obstacles message at or before the scan,
     within 0.15 s; every D/PD box as published, no track-age rule, no temporal buffer), then accumulated as the map.
     'mask_s2' raw boxes, 'mask_s2_m0.4' boxes + 0.4 m margin (GLIM's inflate_margin, no velocity inflation).
  3. ORACLE (upper bound, not a method): the same scans with every point within 0.8 m (horizontal) of the mocap person at the
     scan time removed (GT tracks, robot clock + delta of the map alignment, own_r9a alignment_v2.json as map_eval).
The masked maps share the 'none' run's GLIM poses and map_eval's alignment (kept points placed as map_eval places them); the
mask decision itself uses the exact per-scan chain world -> imu (GLIM pose) -> base_link -> odom (shared odometry at the scan).
STATUS 05/12: items 2 and 3 are NOT reliable post hoc and are off by default (--masking turns them on, diagnostics only): with
either transform (map_eval's median T_odom_world, or the per-scan chain) the S2 boxes sit 0.37-0.5 m from the nearest scan point
(median, 1945), so raw boxes contain no points; GLIM's per-scan pose and the shared EKF odometry do not agree scan by scan at the
box scale. A valid masking baseline / oracle needs them as GLIM variants (BBOX rejection with frame-wise settings: no margin, no
buffer, no velocity inflation; oracle = mocap person boxes as the obstacle stream): new GLIM runs, user OK needed.
usage: map_extras_v2.py [--root NAS sins_map_v2] [--masking] -> eval/results/final_v2/map/map_extras_v2.json"""
import argparse, json, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
import map_eval as ME   # noqa: E402
from harness.gt_mocap import compose   # noqa: E402
from harness.tracks import read_tracks   # noqa: E402
from scipy.spatial import cKDTree   # noqa: E402
SEQS = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
VARS = ['none', 'none2', 'v2d', 'v2dpd', 'dynablox', 'lvdot']
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived')


def typestore():
    sys.path.insert(0, str(REPO / 'eval'))
    from map_obstacles_from_baseline import typestore as ts
    return ts()


def scans(bag):
    """[(t_s, Nx3 GLIM-world points)] per /glim_ros/aligned_points message + the GLIM odom list (as map_eval.load_run)."""
    out, odom = [], []
    with AnyReader([Path(bag)]) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic in ('/glim_ros/aligned_points', '/glim_ros/odom')]):
            m = r.deserialize(raw, c.msgtype); ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if c.topic == '/glim_ros/odom': odom.append((ts, ME.T_of(m.pose.pose.position, m.pose.pose.orientation)))
            else: out.append((ts, ME.xyz_of(m)))
    return out, odom


def boxes(bag, ts):
    """[(t_s, [(cx, cy, cz, yaw, l, w, h)])] D + PD boxes, odom frame, per message."""
    out = []
    with AnyReader([Path(bag)], default_typestore=ts) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/perception/tracked_dynamic_obstacles']):
            m = r.deserialize(raw, c.msgtype); b = []
            for o in m.obstacles:
                if o.status not in (1, 2): continue
                q = o.pose.orientation; yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                b.append((o.pose.position.x, o.pose.position.y, o.pose.position.z, yaw, o.size.x, o.size.y, o.size.z))
            out.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, b))
    return sorted(out, key=lambda x: x[0])


def inside(p, b, margin):
    cx, cy, cz, yaw, l, w, h = b; c, s = np.cos(yaw), np.sin(yaw); dx, dy = p[:, 0] - cx, p[:, 1] - cy
    u, v = c * dx + s * dy, -s * dx + c * dy
    return (np.abs(u) <= l / 2 + margin) & (np.abs(v) <= w / 2 + margin) & (np.abs(p[:, 2] - cz) <= h / 2 + margin)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--root', default=str(NAS / 'sins_map_v2')); ap.add_argument('--masking', action='store_true'); a = ap.parse_args()
    ts = typestore(); res = {}
    al = json.loads((REPO / 'eval/results/own_r9a/alignment_v2.json').read_text())
    for q in SEQS:
        root = Path(a.root) / q
        runs = [f'{v}={root / f"map_{v}"}' for v in VARS]
        maps, info, person, floor = ME.aligned_maps(q, runs, 'none', 'own_r9a')
        # masked maps from the 'none' run (diagnostic only, see STATUS)
        nb = dict(masking=False)
        if a.masking:
            sc, og = scans(root / 'map_none')
            (x, y, yaw), z_off, spread = ME.T_odom_world(og, ME.shared_odom(q), ME.base_to_imu(q))
            cw, sw = np.cos(yaw), np.sin(yaw); T_mo = np.array(al['T_mocap_odom'][q]); delta = al['delta'][q]
            to_odom = lambda p: np.stack([x + cw * p[:, 0] - sw * p[:, 1], y + sw * p[:, 0] + cw * p[:, 1], p[:, 2] + z_off], 1)
            # exact per-scan chain for the mask decision: world -> imu (GLIM pose of that scan) -> base_link (static TF) -> odom
            # (shared /odometry/filtered at the scan stamp), the frame the detector publishes in; map_eval's single median
            # T_odom_world leaves the person's points ~0.5 m from the boxes (its 0.8 m radius), too coarse for a per-scan mask.
            SH = ME.shared_odom(q); sht = np.array([o[0] for o in SH]); Tbi = ME.base_to_imu(q); OG = dict(og)
            def to_odom_exact(t, p):
                Twi = OG.get(t); k = int(np.argmin(np.abs(sht - t)))
                if Twi is None or abs(sht[k] - t) > 0.03: return None
                T = SH[k][1] @ Tbi @ np.linalg.inv(Twi); return p @ T[:3, :3].T + T[:3, 3]
            to_map = lambda po: np.stack([*compose(np.broadcast_to(T_mo, (len(po), 3)), np.c_[po[:, :2], np.zeros(len(po))])[:, :2].T, po[:, 2] - floor], 1)
            B = boxes(NAS / f'sins_final_v2/lab/{q}_r1/S2_{q}', ts); bt = np.array([b[0] for b in B])
            gt = read_tracks(REPO / f'eval/results/own_r9a/{q}/gt/tracks.csv'); gt = gt[gt['track_id'] >= 0]
            gts = gt['t_ns'].to_numpy() * 1e-9; gxy = gt[['x', 'y']].to_numpy()
            acc = {k: [] for k in ('mask_s2', 'mask_s2_m0.4', 'oracle_mocap')}; nb = dict(scans=len(sc), scans_with_boxes=0, gt_matched=0)
            for t, p in sc:
                pm = to_map(to_odom(p)); po = to_odom_exact(t, p)
                if po is None: nb['no_exact_pose'] = nb.get('no_exact_pose', 0) + 1; po = to_odom(p)
                pe = np.c_[compose(np.broadcast_to(T_mo, (len(po), 3)), np.c_[po[:, :2], np.zeros(len(po))])[:, :2], po[:, 2]]   # exact, mocap xy
                i = np.searchsorted(bt, t + 1e-6) - 1; bx = B[i][1] if i >= 0 and t - bt[i] <= 0.15 else []
                nb['scans_with_boxes'] += bool(bx)
                for k, mg in (('mask_s2', 0.0), ('mask_s2_m0.4', 0.4)):
                    rm = np.zeros(len(po), bool)
                    for b in bx: rm |= inside(po, b, mg)
                    acc[k].append(pm[~rm])
                j = np.abs(gts - (t + delta)); sel = j <= 0.06; rm = np.zeros(len(pm), bool)
                if sel.any():
                    nb['gt_matched'] += 1
                    for g in gxy[sel]: rm |= np.hypot(pe[:, 0] - g[0], pe[:, 1] - g[1]) <= 0.8
                acc['oracle_mocap'].append(pm[~rm])
            for k, v in acc.items():
                maps[k] = np.concatenate(v); info[k] = dict(points=len(maps[k]), align_spread_m=spread)
        tree = cKDTree(person); out = {}
        for sd in (1.5, 0.8):
            def split(pm):
                m = (pm[:, 2] >= 0.2) & (pm[:, 2] <= 1.8); d, _ = tree.query(pm[:, :2])
                return ME.voxels(pm[m & (d <= 0.8)], 0.1), ME.voxels(pm[(d > sd) & (pm[:, 2] > 0.1)], 0.1), int((m & (d <= 0.8)).sum())
            parts = {n: split(pm) for n, pm in maps.items()}; ref = parts['none'][1]
            for n, (g, s, gp) in parts.items():
                o = out.setdefault(n, dict(info[n], ghost_voxels=len(g), ghost_points=gp))
                o[f'static_kept_{sd}'] = len(s & ref) / len(ref); o[f'static_voxels_{sd}'] = len(s)
        out['_masking_inputs'] = nb; res[q] = out
        print(q, nb, {n: (o['ghost_voxels'], round(100 * o['static_kept_1.5'], 1), round(100 * o['static_kept_0.8'], 1))
                      for n, o in out.items() if n[0] != '_'}, flush=True)
    names = [n for n in res[SEQS[0]] if n[0] != '_']; g0 = sum(res[q]['none']['ghost_voxels'] for q in SEQS)
    summ = {n: dict(ghost_voxels=sum(res[q][n]['ghost_voxels'] for q in SEQS),
                    person_removed=1 - sum(res[q][n]['ghost_voxels'] for q in SEQS) / g0,
                    static_kept_1_5_mean=float(np.mean([res[q][n]['static_kept_1.5'] for q in SEQS])),
                    static_kept_1_5_min=float(min(res[q][n]['static_kept_1.5'] for q in SEQS)),
                    static_kept_0_8_mean=float(np.mean([res[q][n]['static_kept_0.8'] for q in SEQS])),
                    static_kept_0_8_min=float(min(res[q][n]['static_kept_0.8'] for q in SEQS)),
                    oracle=(n == 'oracle_mocap')) for n in names}
    o = REPO / 'eval/results/final_v2/map/map_extras_v2.json'
    json.dump(dict(rule=__doc__, per_seq=res, summary=summ), open(o, 'w'), indent=1, default=float)
    for n, s in summ.items():
        print(f"{n:14s} ghost {s['ghost_voxels']:6d} removed {100 * s['person_removed']:5.1f}% | static kept 1.5 m mean {100 * s['static_kept_1_5_mean']:5.1f} "
              f"min {100 * s['static_kept_1_5_min']:5.1f} | 0.8 m mean {100 * s['static_kept_0_8_mean']:5.1f} min {100 * s['static_kept_0_8_min']:5.1f}"
              + ('  [ORACLE, upper bound]' if s['oracle'] else ''))


if __name__ == '__main__':
    main()
