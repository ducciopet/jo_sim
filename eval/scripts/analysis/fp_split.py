#!/usr/bin/env python3
"""Split the unmatched predictions (FP, e3 view 'full') of a CODa run by what is around them (paper-session suggestion 3/12):
  displaced : an UNMATCHED annotated agent within R m in the same frame (box off the agent: FP + FN pair)
  duplicate : only MATCHED agents within R m (an extra box on an agent that already has one: fragment)
  left      : no agent within R m now, but one was within R m of that spot in the last T s (memory outlived the agent)
  never     : no agent there now nor in the last T s (clutter / background box)
Agents = every annotated row of the GT CSV (all classes, any motion state, ignored rows included), so 'never' is strict.
usage: fp_split.py --run <bag> --gt <gt.csv> --odom <odom> [--out x.json]"""
import sys, json, argparse, collections
from pathlib import Path
import numpy as np, pandas as pd
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import coda_eval as ce
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, sample_pred_ignorable, _match
from harness.ros_io import load_obstacles, load_odometry
def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--run'); ap.add_argument('--gt'); ap.add_argument('--odom'); ap.add_argument('--out')
    ap.add_argument('--R', type=float, default=2.5); ap.add_argument('--T', type=float, default=20.0)
    a = ap.parse_args()
    # same options as the e3 view
    base = ['--run', a.run, '--gt', a.gt, '--odom', a.odom, '--ignore-undefined']
    sys.argv = ['coda_eval.py'] + base
    p = argparse.ArgumentParser()
    ea = None
    # reuse coda_eval's parser by running its argument section
    import inspect
    src = inspect.getsource(ce.main); src = src[:src.index('    odom = load_odometry')]
    loc = {}; exec(src.replace('def main():', 'def _p():') + '\n    return a', ce.__dict__, loc); ea = loc['_p']()
    odom = load_odometry(ea.odom); gt, ign, frames, _ = ce.build_gt(ea.gt, odom, ea)
    pred, _, _ = load_obstacles(ea.run, ea.topic)
    pred, _, _ = ce.filter_pred(pred, ign, frames, odom, ce.odom_ground_z(ea.odom), ea)
    cfg = EvalConfig(match_dist=ea.match_dist, label_mode='full', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg); IGN = sample_pred_ignorable(pred, grid, cfg)
    raw = pd.read_csv(a.gt); raw = raw[raw['track_id'] >= 0]; raw['t'] = raw['t_ns'] / 1e9
    rt = raw['t'].to_numpy(); rx = raw['x'].to_numpy(); ry = raw['y'].to_numpy()
    C = collections.Counter(); n_fp = 0
    for t, gts, preds, ign in zip(grid, G, P, IGN):
        m, _ = _match(gts, preds, cfg.match_dist)
        mg = {i for i, _, _ in m}; mp = {j for _, j, _ in m}
        for j, pr in enumerate(preds):
            if j in mp or pr[0] in ign: continue
            n_fp += 1; x, y = pr[1], pr[2]
            un = [g for i, g in enumerate(gts) if i not in mg and np.hypot(g[1]-x, g[2]-y) <= a.R]
            ma = [g for i, g in enumerate(gts) if i in mg and np.hypot(g[1]-x, g[2]-y) <= a.R]
            if un: C['displaced'] += 1; continue
            if ma: C['duplicate'] += 1; continue
            now = (np.abs(rt - t) <= 0.15) & (np.hypot(rx - x, ry - y) <= a.R)
            if now.any(): C['agent_not_scored'] += 1; continue   # annotated but outside the scored set (ignored/undefined/range)
            past = (rt < t - 0.15) & (rt >= t - a.T) & (np.hypot(rx - x, ry - y) <= a.R)
            C['left' if past.any() else 'never'] += 1
    out = dict(run=a.run, fp=n_fp, **C)
    print(json.dumps(out))
    if a.out: json.dump(out, open(a.out, 'w'))
main()
