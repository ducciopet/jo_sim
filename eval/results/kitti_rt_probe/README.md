# KITTI real-time probes (1/12/2026, laptop = latency machine, 1 rep, quiet gate). NOT paper profiles.

Latency (scan stamp -> published tracks), median / p90 ms; drops; per-scan DBSCAN and preprocessing medians (det.log).

| seq | paper-v2 (kitti_tracking_v2) | v2pb: budget 20000 | v2pbj: budget 20000 + leaf jump |
|---|---|---|---|
| 0020 | 425 / 650, drops 6.6%, DBSCAN 102, prep 44-59 | 100 / 125, 0, DBSCAN 45, prep 51 | **100 / 100**, 0, DBSCAN 41, prep 48 |
| 0018 | 150 / 175, 0, DBSCAN 38, prep 58-63 | 100 / 125, 0, DBSCAN 21, prep 72 | 100 / 125, 0, DBSCAN 20, prep 54 |
| 0007 | 100 / 125, 0, DBSCAN 45 | 75 / 100, 0, DBSCAN 24, prep 49 | 75 / 100, 0, DBSCAN 23, prep 49 |

- v2pb = paper-v2 + preprocessing downsample_threshold 30000 -> 20000 (existing adaptive voxel). **Correction 2/12:** the claim that 20000 would not act on CODa/DOALS was wrong, see the counts below. Chosen on the latency budget only.
- v2pbj = v2pb + downsample_leaf_jump (sins branch kitti-rt-leafjump af7aba9, default off): the budget voxel reaches its leaf in 1-2 passes instead of up to ~7.
- Remaining: preprocessing ~50 ms per KITTI scan is now the largest stage (raw 115-125k points; Pass 1 two-band voxel + Pass 2 0.2 m grid for static_structures + crops). Next: per-pass timing inside preprocessing, then fix the costliest pass.
- Accuracy NOT measured (KITTI is unseen: it must not drive the choice). Before any adoption: dev A/B x3 for no regression (lab PC), then KITTI scored once as a declared variant.
- The laptop container binary was restored to paper-v2 (220a266) afterwards; the probe binary is kept as local_install/sins/lib/sins/preprocessing_node.kitti_rt_af7aba9.

## Overnight 1-2/12/2026 (chain_overnight_kitti_rt.sh, all runs quiet-gated, 1 rep)

Full KITTI, 21 seqs, latency median / p90 ms (`full21_latency.json`):

| variant | median of medians | medians | p90 median | p90 max | runs p90 > 100 | max drops |
|---|---|---|---|---|---|---|
| paper-v2 (installed binary md5 c582d7fa = 220a266) | 100 | 50-425 | 125 | 650 (0020) | 15/21 | 6.6% (0020) |
| **v2pbjgft**: budget 20000 + leaf jump + flat ground grid (sins f82f5d4) | 75 | 50-75 | 75 | 100 | **0/21** (4 at exactly 100) | **0** |

Note: the paper-v2 manifests list sins_commit f82f5d4 because the field reads the source checkout; the installed preprocessing binary was the restored paper-v2 one (md5 checked after the chain).

Scans over the 20000-point budget with the other datasets' paper-v2 profiles (`over_budget_20000_counts.json`; counted with sins f82f5d4 at budget 20000, cumulative counter printed every 50 scans):

| dataset | scans | over 20000 | max points before budget |
|---|---|---|---|
| CODa (24 windows) | 10550 | 1442 (13.7%; mostly dev 0_w1, 12_w2, 2_w2, 0_w2, 10_w2) | 33580 |
| DOALS (8) | 12650 | 10817 (85.5%) | 50759 |
| JRDB (6) | 7250 | 0 | 8187 |
| lab (6) | 3450 | 0 | 13780 |

So a global 20000 budget would change CODa and DOALS (their accuracy would need rerunning). Recommendation: keep 30000 everywhere except the KITTI profile (budget = sensor-density/compute parameter of the HDL-64), and keep leaf jump + flat ground grid on only in KITTI. Before scoring KITTI: one identity check that the f82f5d4 binary with every new switch off gives the same preprocessed clouds as 220a266 on a CODa window (hash-map change applies to both paths; ground-grid equivalence already 0 differing cells on 300 KITTI + 400 CODa scans).

**Decision (user, 2/12):** the 20000-point budget (+ leaf jump + fast ground grid) is a general switch of SINS, applied by one declared rule: turn it on only for a sensor/dataset where the paper-v2 profile is not real time on the latency machine (any run with p90 > 100 ms or drops). On the laptop that is KITTI only (CODa, lab, DOALS, JRDB all 0 runs over), so the other datasets keep paper-v2 and need no re-evaluation.
