# KITTI real-time probes (1/12/2026, laptop = latency machine, 1 rep, quiet gate). NOT paper profiles.

Latency (scan stamp -> published tracks), median / p90 ms; drops; per-scan DBSCAN and preprocessing medians (det.log).

| seq | paper-v2 (kitti_tracking_v2) | v2pb: budget 20000 | v2pbj: budget 20000 + leaf jump |
|---|---|---|---|
| 0020 | 425 / 650, drops 6.6%, DBSCAN 102, prep 44-59 | 100 / 125, 0, DBSCAN 45, prep 51 | **100 / 100**, 0, DBSCAN 41, prep 48 |
| 0018 | 150 / 175, 0, DBSCAN 38, prep 58-63 | 100 / 125, 0, DBSCAN 21, prep 72 | 100 / 125, 0, DBSCAN 20, prep 54 |
| 0007 | 100 / 125, 0, DBSCAN 45 | 75 / 100, 0, DBSCAN 24, prep 49 | 75 / 100, 0, DBSCAN 23, prep 49 |

- v2pb = paper-v2 + preprocessing downsample_threshold 30000 -> 20000 (existing adaptive voxel; 20000 is above the CODa/DOALS/lab counts after the crop, so it would not act there). Chosen on the latency budget only.
- v2pbj = v2pb + downsample_leaf_jump (sins branch kitti-rt-leafjump af7aba9, default off): the budget voxel reaches its leaf in 1-2 passes instead of up to ~7.
- Remaining: preprocessing ~50 ms per KITTI scan is now the largest stage (raw 115-125k points; Pass 1 two-band voxel + Pass 2 0.2 m grid for static_structures + crops). Next: per-pass timing inside preprocessing, then fix the costliest pass.
- Accuracy NOT measured (KITTI is unseen: it must not drive the choice). Before any adoption: dev A/B x3 for no regression (lab PC), then KITTI scored once as a declared variant.
- The laptop container binary was restored to paper-v2 (220a266) afterwards; the probe binary is kept as local_install/sins/lib/sins/preprocessing_node.kitti_rt_af7aba9.
