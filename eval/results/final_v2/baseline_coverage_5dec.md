# A13 baseline coverage (Dell D7 item 3, 5/12; full table on the Dell eval/results/final_v2/dell_5dec/baseline_coverage.md, NAS copy with the D7 batch)
File listing of NAS derived/baselines_ext + baselines_out and of the score files; nothing rescored. "scored" = a score JSON exists.

| baseline | CODa dev / 11-12 | CODa unseen 2/3/18 | KITTI | JRDB | DOALS | lab |
|---|---|---|---|---|---|---|
| Dynablox | 3 reps, scored 1 rep in the dev/1112 table | 9x3 scored | 21x3 scored | 6x3 scored | 8x3 scored | 18 scored |
| M-detector | as Dynablox | 9x3 scored | 21x3 scored | 6x3 scored | 8x3 scored | 18 scored |
| LV-DOT | NAS: only 16_w1; 0/10/11/12 outputs on the LAPTOP only (bags/lvdot_out) | 9x3 scored | none | none | none | 18 scored |
| Xu | none | none | none | none | none | 18 outputs (NAS xu/lab_laptop, laptop bags/xu_rgbd_out), NO score file |
| CP(UniMT)+SimpleTrack | table rows (52.1 / 58.0), outputs on the LAPTOP only (bags/unimt_out) | 9 scored | 21 scored | 6 scored | 8 scored | 6 scored |
| CP zero-shot (1 and 10 sweeps) | 15+15 scored | 9+9 scored | - | - | 8+8 scored | - |
| EagerMOT (1 cam) | 15 scored 1 rep | 9 | none | none | none | 18 scored (a,b,c) |
| EMMC | 15 scored | 9 scored | 21 scored (+motofix) | none | none | 6 scored |
| DFM | table rows (19.2 / 35.6), outputs on the LAPTOP only (bags/deepfusionmot_out) | 9 scored | 21 scored | none | none | 6 scored |

Crash rates: **Dynablox 0 documented crashes in 177 runs** (DOALS: upstream voxblox TsdfServer SIGSEGV at shutdown AFTER results are
written, not counted). M-detector: DOALS 5 crashed tries in 29 (17%), CODa 1/31, KITTI 1/20 seq.
Gaps: (1) laptop-only outputs (DFM, CP+ST CODa dev/11-12; LV-DOT 0/10/11/12) -> copy to the NAS when the laptop is back on it;
(2) Xu lab has outputs but no score -> lab PC (scoring only); (3) no EMMC/DFM on JRDB/DOALS (by design: camera-LiDAR, no camera calib there? to confirm).
