#!/usr/bin/env python3
"""V5 (9/12, Dell): offline simulation of a 2D-confirmation PUBLICATION GATE on the EXISTING SINS KITTI KRT runs (tag KRT/KRTr2/KRTr3, declared profile
kitti_tracking_v2pbjgft, sins f82f5d4, NAS sins_final_v2/kitti_rt, 21 seq x 3 reps). Scoring/analysis only: no SINS or YOLO run (2D boxes =
crossdomain/yolo2d_kitti/<seq>.csv made for DFM). Rule FIXED before looking (KITTI = reported data, no sweep):
  reliable FOV : the output row's 3D box CENTRE projects into the image (depth > 0) at least 10% of the image size away from every border
                 (u in [0.1 W, 0.9 W], v in [0.1 H, 0.9 H] = track_decay_fov_border_frac 0.10)
  gate (A)     : a row in the reliable FOV is KEPT only if its projected 3D box (8 corners in front of the camera -> 2D bounds) overlaps (intersection area > 0)
                 a YOLO 2D box of a movable class {person, bicycle, car, motorcycle/motorbike, bus, truck} in the current frame or any of the previous 3
                 frames (= track_max_non_yolo_in_fov_frames 3). Rows outside the reliable FOV (border band, behind, out of image) are kept unchanged.
  variant (B)  : the same with the current frame only (informational, DFM-like).
  frames       : the scan frames of <seq>_cam.json; YOLO boxes of a frame = the csv rows with the same stamp (within 20 ms).
Everything is applied to the published output rows (objects of the ObstacleArray, D/PD/static as published) BEFORE the e3 filters; the e3 evaluation is
coda_eval's (same options as final_v2/kitti_rt/e3: camera-only, --ignore-undefined, range 40/25/20 m), modes 'full' and 'merged'.
Outputs per (seq, rep): metrics of none/A/B at 3 ranges; at 40 m also the e3 rows split TP/FP, dropped rows by TP/FP and by kitti_fail FP type, the share of
FP rows in the reliable FOV, and the KITTI result files of the 3 variants for TrackEval (written by --txt).
usage: kitti_gate2d.py [--jobs 6] [--out eval/results/dev/kitti_gate2d]"""
import argparse, collections, json, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/adapters')]
import coda_eval as ce                                                     # noqa: E402
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, sample_pred_ignorable, _match   # noqa: E402
from harness.ros_io import load_obstacles, load_odometry, load_track_classes   # noqa: E402
from harness.tracks import objects, make_tracks, EMPTY_FRAME_ID            # noqa: E402

N = Path('/mnt/konstanz/datasets_SINS/derived')
FI = N / 'final_inputs/kitti'
YOLO = N / 'baselines_ext/crossdomain/yolo2d_kitti'
E3 = REPO / 'eval/results/final_v2/kitti_rt/e3'
SEQ = [f'{i:04d}' for i in range(21)]
MOVABLE = {'person', 'bicycle', 'car', 'motorcycle', 'motorbike', 'bus', 'truck'}
BORDER = 0.10
VARIANTS = ('none', 'A3', 'A0')          # none = ungated control, A3 = current + previous 3 frames, A0 = current frame only
CLS = {'person': 'Pedestrian', 'car': 'Car', 'truck': 'Car', 'bus': 'Car'}


def run_dir(seq, k):
    return N / f'sins_final_v2/kitti_rt/{seq}_r{k}/{"KRT" if k == 1 else f"KRTr{k}"}_v2_kitti_{seq}'


def box_corners(r):
    cs, sn = np.cos(r.yaw), np.sin(r.yaw)
    dx = np.array([1, 1, -1, -1, 1, 1, -1, -1]) * r.l / 2
    dy = np.array([1, -1, -1, 1, 1, -1, -1, 1]) * r.w / 2
    dz = np.array([-1, -1, -1, -1, 1, 1, 1, 1]) * r.h / 2
    return np.stack([r.x + dx * cs - dy * sn, r.y + dx * sn + dy * cs, r.z + dz], axis=1)


def gate_flags(P, cam, yolo_by_t):
    """P: object rows (DataFrame) -> arrays rel (in the reliable FOV), conf3 (overlap in current or previous 3 frames), conf0 (current only), bbox ok."""
    K = np.array(cam['K']); H, W = cam['img_shape']
    ct = np.array([f['t'] for f in cam['frames']]); T = np.array([f['T_cam_odom'] for f in cam['frames']])
    ys = np.array(sorted(yolo_by_t)) / 1e9 if yolo_by_t else np.array([])
    yk = sorted(yolo_by_t)
    def yolo_at(j):                           # YOLO movable-class boxes of cam frame j (stamp within 20 ms)
        if not len(ys):
            return np.zeros((0, 4))
        i = int(np.argmin(np.abs(ys - ct[j])))
        return yolo_by_t[yk[i]] if abs(ys[i] - ct[j]) <= 0.02 else np.zeros((0, 4))
    rel = np.zeros(len(P), bool); c3 = np.zeros(len(P), bool); c0 = np.zeros(len(P), bool)
    cache = {}
    for n, r in enumerate(P.itertuples()):
        t = r.t_ns / 1e9
        k = int(np.argmin(np.abs(ct - t)))
        if abs(ct[k] - t) > 0.06:
            continue                           # no camera pose for this row: kept unchanged
        pc0 = T[k][:3, :3] @ np.array([r.x, r.y, r.z]) + T[k][:3, 3]
        if pc0[2] <= 0:
            continue
        u, v = (K @ pc0)[:2] / pc0[2]
        if not (BORDER * W <= u <= (1 - BORDER) * W and BORDER * H <= v <= (1 - BORDER) * H):
            continue
        rel[n] = True
        pc = box_corners(r) @ T[k][:3, :3].T + T[k][:3, 3]
        front = pc[:, 2] > 0.1
        uv = (pc[front] @ K.T)[:, :2] / pc[front][:, 2:3]
        x1, y1 = uv.min(0); x2, y2 = uv.max(0)

        def ov(j):
            if j < 0:
                return False
            b = cache.get(j)
            if b is None:
                b = cache[j] = yolo_at(j)
            if not len(b):
                return False
            return bool((((np.minimum(x2, b[:, 2]) - np.maximum(x1, b[:, 0])) > 0) & ((np.minimum(y2, b[:, 3]) - np.maximum(y1, b[:, 1])) > 0)).any())
        c0[n] = ov(k)
        c3[n] = c0[n] or ov(k - 1) or ov(k - 2) or ov(k - 3)
    return rel, c3, c0


def with_markers(rows, all_t):
    """rows (DataFrame of kept objects) + empty-frame markers for stamps with no row left (keeps the frame set of the run)."""
    have = set(rows['t_ns'].tolist())
    marks = [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in all_t if t not in have]
    return make_tracks(rows.to_dict('records') + marks)


def txt_lines(P, cam, classes, t0):
    K = np.array(cam['K']); H, W = cam['img_shape']
    ct = np.array([f['t'] for f in cam['frames']]); T = np.array([f['T_cam_odom'] for f in cam['frames']])
    lines = []
    for r in P.itertuples():                  # same conversion as sins_to_kitti.py
        c = classes.get((int(r.t_ns), int(r.track_id)), '')
        kt = CLS.get(str(c).lower())
        if kt is None:
            continue
        t = r.t_ns / 1e9
        k = int(np.argmin(np.abs(ct - t)))
        if abs(ct[k] - t) > 0.06:
            continue
        frame = int(round((t - t0) * 10))
        cs, sn = np.cos(r.yaw), np.sin(r.yaw)
        pc = box_corners(r) @ T[k][:3, :3].T + T[k][:3, 3]
        front = pc[:, 2] > 0.1
        if not front.any():
            continue
        uv = (pc[front] @ K.T)[:, :2] / pc[front][:, 2:3]
        l, tp = np.clip(uv.min(0), 0, [W - 1, H - 1]); rr, b = np.clip(uv.max(0), 0, [W - 1, H - 1])
        if (rr - l) * (b - tp) < 25:
            continue
        ctr = np.array([r.x, r.y, r.z - r.h / 2]) @ T[k][:3, :3].T + T[k][:3, 3]
        hd = np.array([cs, sn, 0.0]) @ T[k][:3, :3].T
        ry = float(np.arctan2(-hd[2], hd[0])); alpha = float(ry - np.arctan2(ctr[0], ctr[2]))
        lines.append((frame, int(r.track_id), f'{frame} {int(r.track_id)} {kt} 0 0 {alpha:.4f} {l:.2f} {tp:.2f} {rr:.2f} {b:.2f} '
                                              f'{r.h:.3f} {r.w:.3f} {r.l:.3f} {ctr[0]:.3f} {ctr[1]:.3f} {ctr[2]:.3f} {ry:.4f} 1.0'))
    lines.sort()
    return ''.join(x[2] + '\n' for x in lines)


def job(args):
    seq, k, out = args
    tag = 'KRT' if k == 1 else f'KRTr{k}'
    j3 = json.load(open(E3 / f'{tag}_{seq}.json'))
    cam = json.load(open(FI / f'{seq}_cam.json'))
    y = pd.read_csv(YOLO / f'{seq}.csv')
    y = y[y['class'].isin(MOVABLE)]
    yolo_by_t = {int(t): g[['x1', 'y1', 'x2', 'y2']].to_numpy(float) for t, g in y.groupby('t_ns')}
    run = run_dir(seq, k)
    pred, _, _ = load_obstacles(str(run))
    allt = np.unique(pred['t_ns'].to_numpy())
    P = objects(pred).reset_index(drop=True)
    rel, c3, c0 = gate_flags(P, cam, yolo_by_t)
    drop = {'A3': rel & ~c3, 'A0': rel & ~c0}
    classes = load_track_classes(str(run))
    t0 = json.load(open(FI / f'{seq}_gt.json'))['t0_ns'] / 1e9
    for v in ('none', 'A3', 'A0'):                       # KITTI result files for TrackEval
        keep = P[~drop[v]] if v != 'none' else P[P['state'].isin(['dynamic', 'potentially_dynamic'])]
        keep = keep[keep['state'].isin(['dynamic', 'potentially_dynamic'])]
        d = Path(out) / 'txt' / v / f'r{k}'; d.mkdir(parents=True, exist_ok=True)
        (d / f'{seq}.txt').write_text(txt_lines(keep, cam, classes, t0))
    flags = {(int(t), int(i)): (bool(a), bool(b), bool(c)) for t, i, a, b, c in zip(P['t_ns'], P['track_id'], rel, drop['A3'], drop['A0'])}
    res = {'rows': int(len(P)), 'rel_rows': int(rel.sum()), 'drop_A3': int(drop['A3'].sum()), 'drop_A0': int(drop['A0'].sum()), 'metrics': {}}
    for rng in (40.0, 25.0, 20.0):
        cfg = dict(j3['config']); cfg.update(gt=str(FI / f'{seq}_gt.csv'), odom=str(FI / f'{seq}_odom'), cam_json=str(FI / f'{seq}_cam.json'), run=str(run), range=rng)
        a = argparse.Namespace(**cfg)
        odom = load_odometry(a.odom)
        gt, ign, frames, _ = ce.build_gt(a.gt, odom, a)
        oz = ce.odom_ground_z(a.odom)
        for v in VARIANTS:
            pv = pred if v == 'none' else with_markers(P[~drop[v]], allt)
            pf, _, _ = ce.filter_pred(pv, ign, frames, odom, oz, a)
            m = {}
            for mode in ('full', 'merged'):
                r = evaluate(gt, pf, EvalConfig(match_dist=a.match_dist, label_mode=mode, skip_missing_gt=False)).to_dict()
                m[mode] = {q: r[q] for q in ('tp', 'fp', 'fn', 'idsw', 'num_gt', 'mota')}
            res['metrics'][f'{int(rng)}|{v}'] = m
            if rng == 40.0 and v == 'none':          # row-level analysis on the ungated e3 sampling (as kitti_fail)
                res['rows40'] = rows40(a, gt, pf, odom, flags, P)
    return (seq, k), res


def rows40(a, gt, pf, odom, flags, P):
    cf = EvalConfig(match_dist=a.match_dist, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cf); G = sample_gt(gt, grid, cf); Pp = sample_pred(pf, grid, cf); IGN = sample_pred_ignorable(pf, grid, cf)
    ft = np.unique(pf['t_ns'].to_numpy()); fts = ft / 1e9
    raw = pd.read_csv(a.gt, keep_default_na=False)
    raw = raw[pd.to_numeric(raw['track_id'], errors='coerce') >= 0].copy()
    for c in ('x', 'y'):
        raw[c] = raw[c].astype(float)
    rt = raw['t_ns'].to_numpy() / 1e9; rx = raw['x'].to_numpy(); ry = raw['y'].to_numpy()
    C = collections.Counter()
    for t, gts, preds, ig in zip(grid, G, Pp, IGN):
        m, _ = _match(gts, preds, cf.match_dist)
        mg = {i for i, _, _ in m}; mp = {j for _, j, _ in m}
        i = np.searchsorted(fts, t, side='right') - 1
        for j, pr in enumerate(preds):
            if pr[0] in ig:
                continue
            rel, d3, d0 = flags.get((int(ft[i]), int(pr[0])), (False, False, False)) if i >= 0 else (False, False, False)
            if j in mp:
                C['tp'] += 1; C['tp_rel'] += rel; C['tp_drop_A3'] += d3; C['tp_drop_A0'] += d0
                continue
            x, y = pr[1], pr[2]
            un = [g for i2, g in enumerate(gts) if i2 not in mg and np.hypot(g[1] - x, g[2] - y) <= 2.5]
            ma = [g for i2, g in enumerate(gts) if i2 in mg and np.hypot(g[1] - x, g[2] - y) <= 2.5]
            if un:
                ty = 'displaced'
            elif ma:
                ty = 'duplicate'
            elif ((np.abs(rt - t) <= 0.15) & (np.hypot(rx - x, ry - y) <= 2.5)).any():
                ty = 'agent_not_scored'
            elif ((rt < t - 0.15) & (rt >= t - 20) & (np.hypot(rx - x, ry - y) <= 2.5)).any():
                ty = 'left'
            else:
                ty = 'never'
            C['fp'] += 1; C['fp_rel'] += rel; C[f'fp_{ty}'] += 1; C[f'fp_{ty}_rel'] += rel
            C['fp_drop_A3'] += d3; C['fp_drop_A0'] += d0
            C[f'fp_{ty}_drop_A3'] += d3; C[f'fp_{ty}_drop_A0'] += d0
    return dict(C)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--out', default=str(REPO / 'eval/results/dev/kitti_gate2d'))
    ap.add_argument('--seqs', nargs='*', default=SEQ)
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    with Pool(a.jobs) as P:
        res = P.map(job, [(s, k, str(out)) for s in a.seqs for k in (1, 2, 3)], chunksize=1)
    json.dump({f'{s}_r{k}': v for (s, k), v in res}, open(out / 'per_run.json', 'w'), indent=1)
    print('per-run json written', len(res))


if __name__ == '__main__':
    main()
