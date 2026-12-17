# SINS today and its limits: consolidated analysis (punk, 17/12/2026, no runs)

User request 17/12: rewrite a sound analysis of how SINS works and its limits, ask the same of other agents, compare.
Four independent analyses: punk (this session), LOQ (eval/ANALYSIS_LOQ_17dec.md), subagents A and B (read-only, scratch
scripts kept as eval/scripts/analysis/fn_stage.py). Every disagreement was checked against the data.
Basis: G0 = sins c9bc2c7, profile coda_v4slg, CODa dev 9 windows, 5 reps (vehmem2 r1 2 3 4 6), e3 view.
12,531 scored GT rows per rep, so 1 MOTA point ~ 125 errors. G0: FN 3661, FP 1093, IDSW 133, MOTA 61.0 (58.0-63.6).

## 1. How SINS works (G0, from the code)
1. LiDAR preprocessing: range crop, point-budget downsample, odom frame; grid ground model (0.25 m cells, memory);
   static_structures node (RANSAC walls) removes wall points.
2. One YOLO-seg + ByteTrack per camera. Scan leaf: masks applied to the LiDAR points of the same scan (motion
   compensated). The mask labels its cluster; it cuts it only with merge evidence (V7e gate); leftover slabs rejoin
   (rejoin_stacked). Mask stall fixes on (yolo_mask_reliable, leaf_sync_own_mask, outputs_only). Seq 10: stereo
   bags restamped +0.38 s.
3. DBSCAN (eps 0.18 -> 0.45 m with range), oriented box per cluster, cross-source fusion.
4. Tracker: 9-state CA Kalman, multi-term score, Hungarian per component. Confirm: >= 4 hits AND (class or observed
   motion). Dynamic: >= 0.25 m/s for 3 ticks (8 / 5 unclassified in / out of FOV, plus corroboration). PD: movable
   class at rest, or >= 20 dynamic ticks. Static: the rest. Class decays after 3 in-FOV ticks without YOLO; persists
   out of FOV. Only D and PD are published.
   Key consequence: a still object without (or after losing) a class can never be PD and is never published.
   Exit-class heir (XC, the only switch that passed the rule) is OFF in G0 (not in coda_v4slg; LOQ's list was wrong).

## 2. Limits, ranked (FN split stage-first: what the agent's OWN object is within 0.5 m; agent A's re-tally)
| stage of the agent's own object | all | outside 16_w1 |
|---|---|---|
| nothing within 0.5 m | 1438 | 512 |
| own track, state static | 1230 | 544 |
| detection only, no track | 539 | 248 |
| D/PD track, match lost to a neighbour / unpublished | 453 | 265 |

1. 16_w1 bike rack: still riders 1474 FN (~11.8 pts). 16_w1 = 50% of dev GT rows; MOTA without the rack riders
   61.0 -> 67.1. Bikes 0.34-0.55 m apart, YOLO ~1 box per 4.5 bikes. Structural; out of scope (user 17/12).
   All four analyses agree. Pooled dev MOTA is half a rack metric: report it also without the rack.
2. Still agents with no class (state): 1230 FN have their own track marked static, 544 outside the rack (~4.3 pts).
   10_w2: 3 standing pedestrians in FOV at 8-15 m, 98% missed for ~9 s each; parked vehicles in FOV 51% missed.
   Fixable. First check (analysis): YOLO miss vs 3-tick class decay on 10_w2.
3. Moving pedestrians out of FOV: 1009 FN (~8 pts). Onset delay (49% missed in the first 0.5 s vs 16% steady,
   ~150 FN); pairs walking together (282: D/PD track present, match to the neighbour); 370 with nothing within 0.5 m
   despite ~44 LiDAR points (not sparsity). Partly fixable; measure onset delay first.
4. FP 1093 (~8.7 pts): ~200 are ignore-disc artefacts (e3ib: 61.0 -> 62.8; 10_w3 truck 108 -> 11). Rest: fragments
   of large objects published D/PD (10_w1, 10_w2, 10_w4). Use e3ib for dev decisions.
5. Run-to-run non-determinism: same binary 58.0-63.6 MOTA, 10_w3 16-278 errors. All tried effects (+0.5..0.8) are
   below it.
6. Minor: rows with 1-5 LiDAR points ~230 FN (structural); IDSW 133 (~1 pt).

What the rejected experiments teach: only input/timing fixes won (scan leaf, seq 10 stereo time, gated cut).
Memory (SM, VM) and geometric splits (RS) fix locally and break as much elsewhere: net ~0. Every cut costs identity
(RS 16_w1 IDSW 43 -> 69). The tracker is not the bottleneck for clustered agents (S3dbg).

## 3. Disagreements and verdicts
- s.97 "displaced = adjacency" (punk) vs A: the neighbour box is nearby but is not the cause. Of the 1108
  "displaced", 394 have their own static track within 0.5 m, 443 nothing. A is right: the proximity labels, tested
  first, hide the stage. s.97 is corrected by this section.
- "published as static" (gap_vm2): B: these are confirmed unclassified tracks below 0.25 m/s, never published; same
  cause as part of "detected, no track". punk check: 945 of 1020 have an own-size static box within 1 m (log
  eval/results/dev/analysis_17dec/static_check_g0.log). Confirmed.
- pdprev seq 0 veto: B: reference artefact (G0 r1 w1 e3 FP outlier). A: real. Check (pdprev seq 0 FN per rep): G0
  1292-1525, SM 1513-1752, S2 1430-1684, RS 1405-1714, S3 1302-1538. A is right for SM/S2/RS; B's outlier is real
  only on e3.
- XC in G0: LOQ yes; code no. LOQ wrong.
- Decision rule (A, B): 45 pairs are not independent (9 windows), a 212-row window weighs as 16_w1, veto depends on the
  number of reference reps. Proposal: A/A calibration with existing G0 reps; window-cluster bootstrap.
- e3 ignores still objects out of FOV, so it cannot reward persistence (persistence off +2.1 on e3); the claim rests
  on pdprev, the noisiest view. Must be said in the paper.

## 4. Next steps (analysis only, no runs)
1. 10_w2 three standing pedestrians: class history (YOLO miss vs decay). 2. Onset delay out of FOV. 3. Dev MOTA with
and without the rack; e3ib as decision view. 4. A/A test of rq_cmp on existing G0 reps. If a run is wanted later:
XC on top of G0.
