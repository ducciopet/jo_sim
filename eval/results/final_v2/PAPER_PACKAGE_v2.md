# paper-v2 results package (30/11/2026)

The reference version for the paper is **paper-v2**. paper-v1 stays tagged and untouched, for traceability.
- **Code:** sins tag `paper-v2` = 220a266; jo_sim tag `paper-v2` = 260d806b.
- **Profiles:** md5s are in `eval/results/final_v2/PROFILES.md`.
- **Change vs v1:** two switches only, both default off in the code and on in every v2 profile:
  - `fusion_timeout_sec 0.0` (NW). The fusion does not wait for the camera clouds. Late YOLO leaves join the next scan, as in v1 (`fusion_late_leaves_max_age 0.3`).
  - `track_assignment_components true` (C7). The Hungarian is solved per connected component of the candidate graph. The optimum is the same; only exact score ties may resolve differently.
- **Why:** both are A/B-tested on the dev sets (lab_queue 53-55).
  - NW halves latency with accuracy unchanged (19/27 rule: 13/27, no vetoes).
  - C7 removes the KITTI association stall (0018: 1339 → 17 ms per tick, drops 94% → 0%).
- **Rejected:** RQ, out-of-FOV re-acquisition (MOTA 58.7 → 50.1, 3/27), and the KITTI 30 m crop (latency barely changes, drops increase).

Sources:
- `eval/results/final_v2/v1_v2_compare.json`;
- `eval/results/final_v2/analysis/`;
- `eval/results/final_v2/kitti/trackeval_official_v1_v2.json`;
- `eval/diagnostics/lab_queue_17nov.md` sections 52-60.

## Real time (lab PC, quiet-gated final runs)

Latency is the time from scan stamp to the recorded tracks (rec − stamp). Values come in ~25 ms steps. The budget is 100 ms per scan at 10 Hz.

| dataset | runs | median ms v1 → v2 | p90 median v1 → v2 | runs p90 > 100 v1 → v2 | drops v2 |
|---|---|---|---|---|---|
| CODa 2/3/18 (unseen) | 27 | 100 → 26 | 124 → 50 | 22 → 0 | max 0.3% |
| CODa tuning 0/10/16 | 45 | 102 → 50 | 163 → 64 | 45 → 5 | max 1.0% |
| CODa 11/12 | 18 | 122 → 49 | 172 → 52 | 18 → 0 | max 0.3% |
| DOALS | 24 | 102 → 26 | 125 → 27 | 24 → 0 | 0 |
| JRDB | 18 | 25 → 17 | 33 → 25 | 0 → 0 | max 0.2% |
| lab (Qualisys) | 36 | 90 → 50 | 112 → 61 | 36 → 0 | max 0.2% |
| KITTI (21 seqs) | 63 | 275 → 100 | 1250 → 125 | 60 → 42 | max 7.4% (v1 94.4%) |

**Honest claim:** v2 runs in real time on CODa, lab, DOALS and JRDB. It does **not** yet on KITTI.
- The tracker is no longer the bottleneck there.
- On the dense HDL-64 scans, the clustering and preprocessing come before the tracker. **Superseded by the laptop measurements (1/12, the latency machine):** DBSCAN 20-45 ms (0020: 102 ms, above the 100 ms period, so scans queue and drop); stamp->detections 125 ms on 0018, 425 ms on 0020, against 49 ms on CODa; about 60-80 ms on 0018 not attributed yet (K1). The older lab-PC figures (DBSCAN 48-52 ms, detections 150-200 ms old on 0018) came from the loaded shared workstation.
- A 30 m crop does not help: it keeps ~94% of the points.
- **Laptop, full KITTI (2/12, 21 seqs, quiet):** paper-v2 median of medians 100 ms, 15/21 runs p90 > 100, 0020 425/650 with 6.6% drops. A declared real-time variant (point budget 20000 instead of 30000 + leaf jump + faster ground grid with cell-identical output; sins branch kitti-rt-leafjump f82f5d4, switches default off) gives **median 50-75, p90 <= 100 on 21/21, no drops**. Its KITTI accuracy is sealed until adoption. The 20000 budget would also act on CODa (13.7% of scans) and DOALS (85.5%), so it is proposed for the KITTI profile only (eval/results/kitti_rt_probe/README.md). **Decision (user, 2/12):** the 20000-point budget (+ leaf jump + fast ground grid) is a general switch of SINS, applied by one declared rule: turn it on only for a sensor/dataset where the paper-v2 profile is not real time on the latency machine (any run with p90 > 100 ms or drops). On the laptop that is KITTI only (CODa, lab, DOALS, JRDB all 0 runs over), so the other datasets keep paper-v2 and need no re-evaluation.

## Accuracy, v1 → v2 (mean over reps)

| set | metric | v1 | v2 | notes |
|---|---|---|---|---|
| CODa 2/3/18 | MOTA | 55.7 | 55.6 | IDSW 223 → 152; recall 67.7 → 67.1 |
| CODa tuning | MOTA | 57.7 | 58.6 | IDSW 211 → 148 |
| CODa 11/12 | MOTA | 44.3 | 45.3 | IDSW 222 → 132 |
| DOALS | point IoU | 59.2 | 59.1 | (the status page showed 0.61 for v1: different pooling. Use 59.2/59.1 from v1_v2_compare.json) |
| JRDB | MOTA | 32.2 | 31.7 | IDSW 3944 → 4415 (+12%): the only accuracy regression outside KITTI |
| lab | MOTA | 93.7 | 96.4 | precision 99.8%, IDSW 3.8 → 0.7 per run |
| KITTI e3 | MOTA | 3.7 | −4.5 | recall 41.6 → 44.5, precision 53.1 → 48.4: the scans that used to be dropped now produce output, mostly FP |

### KITTI official TrackEval

TrackEval 12c8791b, Kitti2DBox, 2D IoU, 21 seqs, 3 reps, the same settings for v1 and v2.

| class | HOTA | DetA | AssA | MOTA | IDF1 | recall | precision |
|---|---|---|---|---|---|---|---|
| Car | 20.5 → 26.1 | 14.6 → 20.4 | 29.4 → 33.8 | 10.7 → 14.0 | 26.2 → 35.0 | 19.5 → 29.2 | 70.6 → 67.1 |
| Pedestrian | 31.6 → 31.5 | | | 16.3 → 3.0 | 44.8 → 40.0 | | 63.9 → 52.6 |

## Per class, CODa 2/3/18 (per_class.py, 3 reps)

| group | recall any (right class) v1 → v2 | precision (false) v1 → v2 |
|---|---|---|
| persons | 76.3 (34.9) → 74.9 (35.9) | 96.0 → 96.1 (1.8) |
| vehicles | 33.2 (23.0) → 42.3 (29.1) | 69.6 → 73.4 (26.6) |
| bikes | 10.0 → 10.4 | |
| class-less boxes | 54.0% → 52.1% of boxes, precision 92.7% | |

## Persistence after a camera-FOV exit (persistence.py, CODa 2/3/18, pooled)

| | v1 | v2 |
|---|---|---|
| moving, S(2 s) / S(5 s), strict | 28% / 12% | 29% / 15% |
| moving, S(2 s) / S(5 s), gap 0.5 s tolerated | 65% / 61% | 74% / 67% |
| still, S(2 s) / S(5 s), gap 0.5 | 69% / 43% (n = 15) | 75% / 50% (n = 15) |
| same identity across exit / stop | 86% / 88% | 92% / 91% |

Exit-loss causes, gap 0.5, v1 → v2:
- losses: 64 → 60;
- "nothing" (legitimate: occlusion, too few points): 18 → 24, now the largest cause at 40%;
- another track took over: 24 → 17;
- detection without a track: 10 → 7;
- same track unpublished or drifted: 12 → 12.

CODa tuning, still S(1 s), gap 0.5: 0.52 → 0.81.

## Caveats to state in the paper

1. **KITTI depth.** The KITTI depth image (the scan projected into cam2 by `bags/replay/lidar_depth_node.py`) is capped at **30 m** (max_depth default, not overridden), in both v1 and v2. The profile comment says 45 m: that is the LiDAR crop, not the depth image. Write 30 m.
2. **pdprev for v2 is not computed on CODa 2/3/18.** The page still shows v1 (SINS 44.5). On the dev sets, NW moved pdprev MOTA from 46.5 to 49.8.
3. **Baseline latency is indicative only.** It was measured on the external Dell (CPU, machine not idle):
   - M-detector: seconds of delay, 23-67% of the scans processed;
   - Dynablox: median 97-98 ms, p90 116-118 ms;
   - DeepFusionMOT tracking alone: up to 241 ms p90;
   - EagerMOT tracking: 2-16 ms;
   - UniMT: processes 1 of 2 scans by design;
   - CenterPoint GPU: not measured. The Dell is off and the lab PC has no CenterPoint environment yet; that awaits the user's OK.
4. **Cross-domain runs (done 30/11–1/12, CODa weights unchanged, 1 rep each; dz from calibration, intensity 0, ±21 m).**
   - Lab MOTA: SINS 96.4, ST 67.2, EMMC 45.3, DFM 28.6.
   - JRDB MOTA: SINS 31.7, ST 26.9 (SINS wins 5/6). EMMC and DFM were not run: the panoramic camera is not supported.
   - DOALS point IoU: **ST 77.4 beats SINS 59.1**; Dynablox 82.2.
   - **KITTI: DFM is the best method not trained on KITTI and beats SINS significantly** (lab_queue 65, `eval/results/final_v2/kitti_baselines/`).

     | Method | 40 m | 25 m | 20 m |
     |---|---|---|---|
     | DFM | 33.5 | 50.0 | 63.5 |
     | SINS | −4.5 | 13.5 | 24.6 |
     | EMMC | −28.0 | −41.3 | −47.1 |
     | ST | −24.1 | −35.8 | −46.2 |
     | Dynablox | −23.5 | −34.9 | −47.1 |
     | M-detector | −150.2 | −196.1 | −242.8 |

     Pooled e3 MOTA.
   - SINS vs DFM: diff −38.0 / −36.5 / −38.9, the 95% CI excludes 0, SINS better on only 1 / 1 / 3 of 21 sequences: verdict **worse**.
   - Vs EMMC, ST and Dynablox: comparable at every range. Vs M-detector: better.
   - Write this plainly. DFM's precision (~83%) suggests the 2D camera confirmation removes the cross-domain ST pedestrian false positives. The Dell's input check matched only 37% of the 3D pedestrians to a 2D box (cars 97%).
   - 91 motorbike and 52 dog 2D boxes were not passed to the trackers. That is a class-map spelling issue, the same as on CODa.
5. **Framing (unchanged):**
   - SINS is comparable to, not better than, the CODa-trained trackers on CODa: EMMC 65.7 vs SINS 55.6 on 2/3/18, and 71.4 vs 45.3 on 11/12.
   - Its strength is no training plus sensor versatility.
   - It is clearly ahead of every method not trained on the dataset on CODa, lab and JRDB, but **not on KITTI**, where CODa-trained DFM wins, nor on DOALS, where Dynablox and CODa-trained ST win.
   - It now runs in real time on four of the five datasets.
   - The Marina di Pisa street is not reported; ForeLab replaces it.
6. **No exact C7 identity test.** It would need a tracker-only replay of one recorded detection stream; it was not done. Live runs differ by more than the off/on gap, because the upstream timing is non-deterministic.
