# Seq 10 without its own profile (14/12, laptop)

Stereo frames of CODa seq 10 show the scene +0.34..0.44 s after their stamp (flow_lag.py: image motion vs LiDAR yaw rate, no GT,
no YOLO; GT-vs-YOLO gave +0.32..0.50; other seqs and the front ZED ~0). Correction moved into the INPUT: coda10_<w>_stereo_tc
(coda_stereo_bag.py --time-offset 0.38): frames are delivered when captured, for every method.

P = coda_v4slg10 (image_time_offset 0.4 on the original bags: the image arrives 0.4 s before a real camera could deliver it)
T = coda_v4slg (the single profile) on the corrected bags. 5 windows x 2 reps (rep 3 skipped: laptop free until 17:30).

| e3 pooled MOTA | r1 | r2 | mean |
|---|---|---|---|
| P | 51.5 | 58.6 | 55.0 |
| T | 55.6 | 59.5 | 57.6 (+2.5) |

- window x rep: T better in 7/10 (10_w1 2/2, 10_w3 2/2, 10_w4 2/2, 10_w2 1/2, 10_w5 0/2: 82.9/82.9 -> 81.9/76.9)
- testing frames: 51.0/59.6 -> 54.3/57.9 (mean +0.8); pdprev 44.3/50.6 -> 48.5/51.0; state 52.6/59.8 -> 56.9/60.8
- FP 889/600 -> 731/603, FN 1296/1249 -> 1234/1173, **IDSW 43/51 -> 72/86** (to look at)
- 10_w1 is very noisy (P -17.4 vs +22.1 between reps)
Raw per window: table_raw.txt (eval/scripts/analysis/seq10tc_table.py). Container restored to paper-v2 220a266 afterwards
(md5 in eval/results/latency_laptop_cutgate/MD5_paper_v2_restored_laptop.txt; no laptop backup of the paper-v2 binaries exists).
