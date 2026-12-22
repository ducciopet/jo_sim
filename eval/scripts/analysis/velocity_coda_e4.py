#!/usr/bin/env python3
"""A3 (5/12, Dell, laptop request; scoring of EXISTING outputs, no runs): velocity accuracy on CODa, all splits.
Uses eval/analysis/velocity_eval.py unchanged (from_coda-style GT, same filters as e3), pools pairs over windows x reps per
(split, method). SINS v2 S2: 'own' (published Kalman velocity) and 'derived'; baselines: 'derived' only (their exporters
write no velocity: the vx/vy columns are empty; checked below and printed as n_rows_with_vx).
splits: dev (0/10/16), 1112, new (2/3/18).  Output: eval/results/final_v2/dell_5dec/velocity/<split>.json + summary.txt
usage: velocity_coda_dell.py [--splits dev 1112 new] [--jobs 8]"""
import argparse, json, sys, io
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/adapters'), str(REPO / 'eval/analysis')]
import coda_eval as ce                                    # noqa: E402
import velocity_eval as ve                                # noqa: E402
from harness.ros_io import load_obstacles, load_odometry  # noqa: E402
from harness.tracks import objects                        # noqa: E402
from marker_adapter import load_marker_boxes              # noqa: E402
from points_adapter import load_dynamic_points            # noqa: E402

import os
# 22/12 LOQ copy of velocity_coda_dell.py: data root from SINS_DATA, --out, --ignore-order (joint = e4), --methods; nothing else
N = Path(os.environ.get('SINS_DATA', '/media/duccio/KINGSTON/datasets_SINS')) / 'derived'
ORDER = 'before'
BX = N / 'baselines_ext'
CW = N / 'coda_windows'
OUT = REPO / 'eval/results/final_v2/dell_5dec/velocity'
TOPIC = {'dynablox': ('/motion_detector/visualization/clusters', True), 'mdetector': ('/m_detector/point_out', None),
         'lvdot': ('/onboard_detector/dynamic_bboxes', False)}
WIN = {'dev': ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1'],
       '1112': ['11_w1', '11_w2', '11_w3', '12_w1', '12_w2', '12_w3'],
       'new': ['2_w1', '2_w2', '2_w3', '2_w4', '3_w1', '3_w2', '18_w1', '18_w2', '18_w3']}


def cid(w):
    return f'coda{w}' if w[0] != 'w' else f'coda0_{w}'


def arms(split):
    """[(method, rep, window, kind, path)]"""
    A = []
    for w in WIN[split]:
        c = cid(w)
        reps = 5 if split == 'dev' else 3
        sd = 'coda_new' if split == 'new' else 'coda'
        for k in range(1, reps + 1):
            A.append(('SINS v2 S2', f'r{k}', w, 'sins', N / f'sins_final_v2/{sd}/{w}_r{k}/S2{"" if k == 1 else "r" + str(k)}_v2_{c}'))
        if split == 'new':
            for nm, p in (('EagerMOT (1 cam)', BX / f'eagermot/coda_2_3_18/EM/{c}.csv'), ('EMMC', BX / f'eagermot/coda_2_3_18/EMMC/{c}.csv'),
                          ('DeepFusionMOT', BX / f'deepfusionmot/coda_2_3_18/{c}.csv'),
                          ('CP(CODa)+SimpleTrack', BX / f'unimt_coda/coda_2_3_18/{c}_tracks.csv'),
                          ('CenterPoint zero-shot 10sc', BX / f'centerpoint_zeroshot/coda_2_3_18/10sweep/{c}_tracks.csv'),
                          ('CenterPoint zero-shot 1sc', BX / f'centerpoint_zeroshot/coda_2_3_18/1sweep/{c}_tracks.csv')):
                A.append((nm, 'r1', w, 'csv', p))
            for r, s in ((1, ''), (2, '2'), (3, '3')):
                A.append(('Dynablox', f'F{s}', w, 'dynablox', BX / f'dynablox/coda_new_laptop/dynabloxF{s}_{c}.bag'))
                A.append(('M-detector', f'F{s}', w, 'mdetector', BX / f'mdetector/coda_new_laptop/mdetectorF{s}_{c}.bag'))
                A.append(('LV-DOT', f'F{r}', w, 'lvdot', BX / f'lvdot/coda_v2/lvdotF{r}_{c}.bag'))
        else:
            A.append(('EMMC', 'r1', w, 'csv', N / f'baselines_out/eagermot_mc_out/eagermot_{c}.csv'))
            A.append(('CenterPoint zero-shot 10sc', 'r1', w, 'csv', BX / f'centerpoint_zeroshot/coda_10sweep/{c}.csv'))
            for r, s in ((1, ''), (2, '2'), (3, '3')):
                A.append(('Dynablox', f'F{s}', w, 'dynablox', (N / 'baselines_out' if s == '' else BX / 'dynablox/coda') / f'dynabloxF{s}_{c}.bag'))
                A.append(('M-detector', f'F{s}', w, 'mdetector', (N / 'baselines_out' if s == '' else BX / 'mdetector/coda') / f'mdetectorF{s}_{c}.bag'))
                A.append(('LV-DOT', f'F{r}', w, 'lvdot', BX / f'lvdot/coda_v2/lvdotF{r}_{c}.bag'))
    return A


def one(job):
    split, method, rep, w, kind, path, order = job
    path = Path(path)
    if not path.exists():
        return job, None, 'missing'
    try:
        c = cid(w)
        a = argparse.Namespace(gt_csv=str(CW / f'{c}_gt.csv'), odom=str(CW / f'{c}_odom'), run=str(path), method='sins', range=20.0, match_dist=1.0,
                               camera_only=False, cam_json=None, extra_ignore=None, ignore_order=order)
        if kind == 'sins':
            gt, pred = ve.from_coda(a)
        else:
            # same GT / filters as from_coda, prediction from the baseline's own file
            odom = load_odometry(a.odom)
            ns = argparse.Namespace(camera_only=False, dyn_speed=0.3, ignore_undefined=True, min_pts=1, min_range=1.2,
                                    pd_everywhere=False, pd_prev_observable=False, range=20.0, state_buffer=0.0)
            g0, ign, frames, _ = ce.build_gt(a.gt_csv, odom, ns)
            raw = pd.read_csv(a.gt_csv, keep_default_na=False)
            raw = raw[pd.to_numeric(raw['track_id'], errors='coerce') >= 0].copy()
            for k in ('x', 'y'):
                raw[k] = raw[k].astype(float)
            raw['t_ns'] = raw['t_ns'].astype('int64'); raw['track_id'] = raw['track_id'].astype('int64')
            if kind == 'csv':
                pred = ce.load_csv_tracks(str(path))
            else:
                tp, ids = TOPIC[kind]
                pred = load_dynamic_points(str(path), tp, min_points=20) if ids is None else load_marker_boxes(str(path), tp, persistent_ids=ids)
            fargs = argparse.Namespace(range=20.0, min_range=1.2, max_height=2.5, camera_only=False, ignore_dist=1.0, ignore_box=False, extra_ignore=None, match_dist=1.0, cam_json=None, extra_ignore_dist=0.3, extra_ignore_dt=0.5)
            gate = None
            if order == 'joint': pred, gate, _ = ce.joint_ignore(pred, ign, frames, odom, ce.odom_ground_z(a.odom), fargs)
            else: pred, _, _ = ce.filter_pred(pred, ign, frames, odom, ce.odom_ground_z(a.odom), fargs)
            rv, pred = ve.with_velocities(raw[['t_ns', 'track_id', 'x', 'y']], pred)
            if gate is not None: pred = ve.gate_output(g0, pred, gate)
            gt = objects(g0)[['t_ns', 'track_id', 'x', 'y']].merge(rv[['t_ns', 'track_id', 'gvx', 'gvy']], on=['t_ns', 'track_id'], how='left')
        df = ve.match_pairs(gt, pred, 1.0)
        nvx = int((pd.to_numeric(pred['vx'], errors='coerce').fillna(0) != 0).sum()) if 'vx' in pred else 0   # adapters fill 0.0 placeholders: only non-zero counts as a published velocity
        return job, df, dict(pred_rows=int(len(pred)), pred_rows_with_vx=nvx)
    except Exception as e:                                  # reported, never hidden
        return job, None, f'ERROR {type(e).__name__}: {e}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--splits', nargs='+', default=['dev', '1112', 'new'])
    ap.add_argument('--jobs', type=int, default=8)
    ap.add_argument('--only-sins', action='store_true', help='score only the SINS arms; outputs <split>_sins.json (the first run of this script looked for r2..r5 under the wrong directory name)')
    ap.add_argument('--out'); ap.add_argument('--ignore-order', default='before'); ap.add_argument('--skip', nargs='*', default=[])
    a = ap.parse_args()
    global OUT
    OUT = Path(a.out) if a.out else OUT
    OUT.mkdir(parents=True, exist_ok=True)
    lines = []
    for split in a.splits:
        jobs = [(split, m, r, w, k, str(p), a.ignore_order) for (m, r, w, k, p) in arms(split) if m not in a.skip and not a.only_sins or m.startswith('SINS')]
        with Pool(a.jobs) as P:
            res = P.map(one, jobs, chunksize=1)
        pools, info, status = {}, {}, {}
        for job, df, meta in res:
            m = job[1]
            S = status.setdefault(m, dict(ok=0, missing=0, error=[], windows=set(), reps=set()))
            if df is None:
                if meta == 'missing':
                    S['missing'] += 1
                else:
                    S['error'].append(f'{job[3]} {job[2]}: {meta}')
                continue
            S['ok'] += 1; S['windows'].add(job[3]); S['reps'].add(job[2])
            pools.setdefault(m, []).append(df)
            for k, v in meta.items():
                info.setdefault(m, {}).setdefault(k, 0)
                info[m][k] += v
        out = {}
        for m, L in pools.items():
            D = pd.concat(L, ignore_index=True)
            out[m] = dict(runs=status[m]['ok'], windows=sorted(status[m]['windows']), reps=sorted(status[m]['reps']), missing_files=status[m]['missing'],
                          **info.get(m, {}), derived=ve.stats(D, 'derived'))
            if m.startswith('SINS'):
                out[m]['own'] = ve.stats(D, 'own')
        for m, S in status.items():
            if m not in out:
                out[m] = dict(runs=0, missing_files=S['missing'], errors=S['error'][:3])
            elif S['error']:
                out[m]['errors'] = S['error'][:3]
        json.dump(out, open(OUT / (f'{split}_sins.json' if a.only_sins else f'{split}.json'), 'w'), indent=1, default=str)
        lines.append(f'== {split}  (pooled over windows x reps; moving = GT speed >= 0.3 m/s; heading where GT speed >= 0.5)')
        lines.append(f"{'method':28s} {'kind':8s} runs  win rows_vx!=0 | matched cov_vel | spd_med spd_p90 bias | head_med head_p90 | still_spur")
        for m, o in out.items():
            for kind in ('own', 'derived'):
                if kind not in o:
                    continue
                s = o[kind]; mv = s.get('moving', {}); st = s.get('still', {})
                lines.append(f"{m:28s} {kind:8s} {o['runs']:4d} {len(o['windows']):3d} {o.get('pred_rows_with_vx', 0):7d} | "
                             f"{s.get('matched_moving')} {s.get('with_velocity_moving')} | {mv.get('speed_err_median')} {mv.get('speed_err_p90')} {mv.get('speed_bias')} | "
                             f"{mv.get('heading_err_median_deg')} {mv.get('heading_err_p90_deg')} | {st.get('spurious_motion_share')}")
            if o['runs'] == 0:
                lines.append(f"{m:28s} NO OUTPUT scored: missing {o.get('missing_files')} errors {o.get('errors')}")
        print('\n'.join(lines[-(len(out) * 2 + 4):]), flush=True)
    (OUT / ('summary_sins.txt' if a.only_sins else 'summary.txt')).write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
