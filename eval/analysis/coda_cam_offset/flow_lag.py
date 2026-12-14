#!/usr/bin/env python3
"""
Camera time offset WITHOUT ground truth and WITHOUT YOLO (14/12): the image's horizontal motion (phase correlation between
consecutive frames) is cross-correlated with the robot yaw rate from the LiDAR poses (CODa poses/dense).
Hypothesis as in offset_measure.py: an image stamped s shows the scene at s + c; c = lag of the best |correlation|.
Stereo cam0 (2d_rect) is stamped like our conversion (coda_stereo_bag.py): t_scan[frame index]. The front ZED cam3 (2d_raw)
carries its own nanosecond stamp in the file name, so it is an independent reference.
usage: flow_lag.py <coda root> <window gt json> [...]     -> one line per window and camera + results/flow_lag_<win>.json
"""
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

LAGS = np.round(np.arange(-1.0, 1.0001, 0.02), 2)


def gray_small(p, f=8):
    im = Image.open(p).convert('L')
    im = im.resize((im.width // f, im.height // f), Image.BILINEAR)
    a = np.asarray(im, np.float32)
    a = a - a.mean()
    return a * np.outer(np.hanning(a.shape[0]), np.hanning(a.shape[1]))


def shift_x(a, b):
    F = np.fft.fft2(a) * np.conj(np.fft.fft2(b))
    r = np.fft.ifft2(F / (np.abs(F) + 1e-9)).real
    iy, ix = np.unravel_index(np.argmax(r), r.shape)
    return ix - r.shape[1] if ix > r.shape[1] // 2 else ix


def rate_series(stamps, paths):
    t, v, prev = [], [], None
    for s, p in zip(stamps, paths):
        g = gray_small(p)
        if prev is not None and s > prev[0]:
            t.append(0.5 * (s + prev[0]))
            v.append(shift_x(g, prev[1]) / (s - prev[0]))
        prev = (s, g)
    return np.array(t), np.array(v, float)


def yaw_rate(poses):
    ts, qw, qx, qy, qz = poses[:, 0], poses[:, 4], poses[:, 5], poses[:, 6], poses[:, 7]
    yaw = np.unwrap(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy ** 2 + qz ** 2)))
    return 0.5 * (ts[1:] + ts[:-1]), np.diff(yaw) / np.diff(ts)


def best_lag(t, v, ty, wy):
    ok = np.isfinite(v)
    t, v = t[ok], np.clip(v[ok], *np.percentile(v[ok], [1, 99]))
    cs = []
    for c in LAGS:
        y = np.interp(t + c, ty, wy, left=np.nan, right=np.nan)
        m = np.isfinite(y)
        cs.append(np.corrcoef(v[m], y[m])[0, 1] if m.sum() > 20 else np.nan)
    cs = np.array(cs)
    i = int(np.nanargmax(np.abs(cs)))
    return float(LAGS[i]), float(cs[i]), float(cs[LAGS == 0][0]), cs


def main():
    root = Path(sys.argv[1])
    out = Path(__file__).parent / 'results'
    for gj in sys.argv[2:]:
        w = json.load(open(gj))
        seq, a, b = w['seq'], w['first'], w['last']
        win = Path(gj).name.replace('_gt.json', '')
        t_scan = np.loadtxt(root / 'timestamps' / f'{seq}.txt')
        ty, wy = yaw_rate(np.loadtxt(root / 'poses' / 'dense' / f'{seq}.txt'))
        res = {'win': win, 'yaw_rate_std': float(np.std(wy[(ty > t_scan[a]) & (ty < t_scan[b])]))}
        cams = {'stereo_cam0': [(t_scan[i], root / '2d_rect' / 'cam0' / seq / f'2d_rect_cam0_{seq}_{i}.png')
                                for i in range(a, b + 1)]}
        d3 = root / '2d_raw' / 'cam3' / seq
        if d3.exists():
            z = sorted((int(p.stem.split('_')[-1]) * 1e-9, p) for p in d3.glob(f'2d_raw_cam3_{seq}_*.png'))
            cams['front_cam3'] = [(s, p) for s, p in z if t_scan[a] <= s <= t_scan[b]]
        for cam, lst in cams.items():
            lst = [(s, p) for s, p in lst if Path(p).exists()]
            if len(lst) < 30:
                print(f'{win:10s} {cam:12s} only {len(lst)} images', flush=True)
                continue
            t, v = rate_series([s for s, _ in lst], [p for _, p in lst])
            c, r, r0, cs = best_lag(t, v, ty, wy)
            res[cam] = {'offset_s': c, 'corr': r, 'corr_at0': r0, 'n': len(lst), 'curve': cs.tolist()}
            print(f'{win:10s} {cam:12s} offset {c:+.2f} s  corr {r:+.3f} (at 0 {r0:+.3f})  n {len(lst)}', flush=True)
        json.dump(res, open(out / f'flow_lag_{win}.json', 'w'))


if __name__ == '__main__':
    main()
