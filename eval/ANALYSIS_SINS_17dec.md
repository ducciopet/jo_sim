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
   61.0 -> 67.1. Nearest-neighbour distance of 16_w1 Bike/Scooter GT: median 0.65 m, p25 0.47 m; YOLO stereo 0.9 bicycle/motorbike boxes per frame vs 4.49 GT riders in view (verified on G0 16_w1 r1). Structural; out of scope (user 17/12).
   All four analyses agree. Pooled dev MOTA is half a rack metric: report it also without the rack.
2. Still agents with no class (state): 1230 FN have their own track marked static, 544 outside the rack (~4.3 pts).
   10_w2: 3 standing pedestrians in FOV at 8-15 m, 98% missed for ~9 s each; parked vehicles in FOV 51% missed.
   Fixable. First check (analysis): YOLO miss vs 3-tick class decay on 10_w2.
3. Moving pedestrians out of FOV: 1009 FN (~8 pts). Onset delay (49% missed in the first 0.5 s vs 16% steady,
   ~150 FN); pairs walking together (282: D/PD track present, match to the neighbour); 370 with nothing within 0.5 m
   despite ~44 LiDAR points (not sparsity). Partly fixable; measure onset delay first.
4. FP 1093 (~8.7 pts): ~200 are ignore-disc artefacts (e3ib: 61.0 -> 62.8; 10_w3 truck 108 -> 11). Rest: fragments
   of large objects published D/PD (10_w1, 10_w2, 10_w4). Use e3ib for dev decisions.
5. Run-to-run non-determinism: same binary 58.0-63.6 MOTA, 10_w3 FP 11-273 per rep (G0 e3 JSONs); cause not verified. All tried effects (+0.5..0.8) are
   below it.
6. Minor: FN with 1-5 LiDAR points and nothing within 0.5 m ~278/rep (riders 203, ~2.2 pts; from fn_stage_g0); IDSW 133 (~1 pt).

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

## 5. Follow-up analyses (user OK 17/12 "fai le analisi"; G0 5 reps, no runs)
Scripts: eval/scripts/analysis/{rows_g0.py, fp_clutter_cls.py, aa_rule.py}; outputs eval/results/dev/analysis_17dec/.

1. Still agents without a class (in FOV, outside 16_w1, own static track): 295 FN/rep. The fused detection is there
   but carries NO class in 97% of the rows, and the track never had a class: it is not the 3-tick decay, YOLO never
   labels them. 10_w2 ids 7/8/9 (h 1.1-1.3 m): people seated at tables behind the planters, mostly occluded
   (frames front/stereo_10w2_t12.jpg); YOLO sees 0-2 of the 5 pedestrians in view. Parked vehicles in FOV (10_w1, w2,
   194 rows/rep): no class either. Not a tracker fix: camera recall (occlusion, seated, parked); by design an
   unclassified still object is static.
2. Moving pedestrians out of FOV (1009 FN): miss rate by time since the agent appears moving out of FOV 36% (0-0.5 s),
   26% (0.5-1), 19% (1-2), 14-15% after: onset delay ~125 FN/rep (~1 pt). Agents that walk out of the FOV while
   tracked: 7% missed (persistence works). Steady losses of agents born out of FOV: no detection within 0.5 m 370
   (16_w1 173, 10_w2 80, 10_w5 74; cause NOT verified: merge into another cluster is a hypothesis), static track 277, D/PD track near but match
   lost 282, detection without track 79.
3. Dev MOTA (e3, mean 5 reps): all 61.0; rack bike rows ignored 67.1 (65.7-69.7); without 16_w1 57.9; 16_w1 alone
   64.1. e3ib: 62.8 / 69.2 / 61.4. Seq 0 + 10 are harder than 16_w1 once the rack is removed.
4. A/A of rq_cmp (G0 vs G0, bootstrap 5000 draws 5 vs 5): false ADOPT 0.4-2% per view (0.5% on e3 with no veto):
   the sign test is conservative. But at least one veto among the 21 checks fires in 40% of identical draws
   (seq 16 ~22% per view, driven by G0 r3; seq 0 e3/test 18%); 2-vs-3 splits: 7/10 with a veto. pdprev seq 0 alone:
   3%, so the SM/S2/RS pdprev seq 0 vetoes stand, but the veto rule as a whole is unreliable: require a veto in >= 2
   views or a bootstrap p.
5. Clutter FP ("no GT within 2.5 m", 788/rep):
   - 365 lie on an ANNOTATED object's box (pickup 129, delivery truck 101, pedestrian 70). About 220 of them are
     annotated objects in our ignore regions (still out of FOV / out of range) whose pieces fall outside the 1 m
     ignore disc: an artefact of OUR evaluation, removed by e3ib (FP 1093 -> 873; 10_w3 108 -> 11). The 10_w3
     delivery truck IS annotated (correcting "unannotated truck" in earlier notes). The other ~145 are extra pieces
     of scored large vehicles (fragmentation, ours).
   - 119 YOLO-classified, living > 3 s, no annotation nearby (truck 58, bicycle 42, person 17; ~8 tracks/rep,
     w1 74): probable GT omissions (dataset), not verified frame by frame.
   - 304 short-lived or never classified (10_w2 140, w2 41): our clutter.
   Real FP of SINS ~ 450 clutter + 255 displaced + 49 near-GT.

## 6. Audit of every claim (17/12, user: "non andare mai più a memoria")
Each number in this file and in the artifact "SINS Sviluppi" was re-checked against its source. Corrections:
- rule threshold with 5 reps is 30/45 (p <= P19 = 0.026), not "~28/45" (computed from rq_cmp.py's P19);
- V7b/c/d 9-14/27 (COORDINATION V7 row), not 10-14; seq 10 stereo fix 55.0 -> 57.6 is seq 10 only, 2 reps (seq10tc/SUMMARY.md);
- rack spacing, all 16_w1 Bike/Scooter: median 0.65 m (p25 0.47). LOQ's 0.34-0.55 m is the median for the SWALLOWED bikes only (LOQ 100da69c; not re-measured here): both stand, each for its own population; YOLO 0.9 boxes vs 4.49 GT riders per stereo frame (re-measured);
- low-point FN 278 (riders 203), not 230; "370 merged into another cluster" and "non-determinism from YOLO timing" were
  hypotheses, now marked not verified;
- the 10_w3 truck is annotated (s.99). Verified as stated: V7e 16/27 59.1 -> 60.3 (COORDINATION Q5), XC 19/27 +0.7
  (lab_queue 1855), LU 14/27 -0.8, V6 59.8 -> 43.7, VB FM/AP/SA, VM2 19/45 61.1 vs 60.9, SM3, RS, fast DBSCAN and
  TensorRT (FUTURE_WORK), still vehicles in FOV 51% missed, still pedestrians in FOV outside 16_w1 98% missed.

## 7. Re-check of the versions table against verdict files (17/12, permanent rule: docs are leads, not sources)
- XC: eval/results/dev/exitclass/coda/exitclass_verdict.json 'rule': 19/27 p 0.026, 58.4 -> 59.1, no veto. OK.
- LU (V4): eval/results/dev/lateunique/lateunique_verdict.log: 14/27, 58.6 -> 57.8 (-0.9), seq 16 VETO. Corrected (was -0.8, no veto).
- V7b/c/d: NAS dev/scanleaf{2,3,4}_dell/scanleaf_verdict_{SLW,SLWF,SLX,SLXF,SLXR}.log: 10, 9, 11, 10, 14/27; seq 16 veto in e3 for
  SLW/SLWF/SLX/SLXF, SLXR (V7d) only in e3/test. Corrected wording.
- V7e: NAS dev/cutgate_dell/scanleaf_verdict_SLG.log: 16/27, 59.1 -> 60.3, no veto. OK.
- V6: eval/results/dev/retrofusion_sf_dell/retrofusion_verdict.log: 4/27, 59.8 -> 43.7, veto seq 0/10/16. OK.
- VB: eval/results/dev/vehbox/rq_cmp_vb.txt: FM 2/27 -11.4 veto all; AP 10/27 +0.0; SA 14/27 -0.9 veto seq 10. OK.
- VM2: eval/results/dev/vehmem2/rq_cmp_vm2_5reps.txt: 19/45, 61.1 vs 60.9. OK.
