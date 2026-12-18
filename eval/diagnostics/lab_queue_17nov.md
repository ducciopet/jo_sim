# Lab PC queue, 17/11 (afternoon/evening) — summary for the laptop session

Code: sins branch `floor-carrier`, local on the lab PC (not pushed yet): 6cd67e5 floor_source + track_class_anchor_carrier,
cec8e5e track_point_shift_veto_unclassified_only. All default off.

## 1. A/B carrier + A (lab_carrier.sh), x3 alternated in one chain

### Lab (6 Qualisys seqs, GT person only, --annotated-classes person) — eval/results/lab_carrier

| | indoor LIN2 | lab_uc LUC (lab_u + carrier) | lab_uca LUCA (+ A) |
|---|---|---|---|
| MOTA full a/b/c | 97.8 / 97.9 / 98.0 | 93.9 / 94.0 / 93.1 | 94.9 / 88.2 / 96.4 |
| IDF1 | 98.6 / 99.0 / 99.0 | 87.1 / 88.3 / 88.0 | 87.7 / 86.1 / 98.2 |
| FP | 9 / 7 / 2 | 19 / 30 / 51 | 15 / 39 / 15 |
| FN | 55 / 53 / 55 | 154 / 139 / 147 | 130 / 297 / 87 |
| IDSW | 1 / 0 / 0 | 4 / 4 / 2 | 3 / 5 / 2 |
| MOTA dynamic_only | 90.1 / 91.1 / 90.7 | 86.4 / 86.8 / 86.4 | 88.4 / 86.1 / 88.0 |
| recall D | 94.7 / 95.5 / 94.5 | 91.7 / 92.8 / 92.6 | 93.6 / 92.6 / 93.0 |
| latency med / p90 (ms) | 93.5 / 122 | 78 / 105 | 79.5 / 105 |

Reading: carrier closes the lab_u FP (211-334 -> 19-51; lab_u bare from lab_unified: MOTA 83.5-85.4). A: dynamic_only +1
on average. Residual gap = FN on the STANDING person: 1950 ~70 FN in 5 of 6 lab_u runs (indoor 2), 1947 intermittent
(LUCAb 180), 1952 27-28 for all profiles. The extra lifecycle replay (lab_uca 1947) did not catch a class clear.

## State at ~18:00 (usage limit reached on the lab session)
- sins floor-carrier pushed: ducciopet/sins main = cec8e5e; submodule pointer 0a8f097.
- CODa split metadata in eval/datasets/coda_metadata/ (f967db0).
- A/B chain (lab_carrier.sh, background) still running: CODa runs DONE (LXI/LXC/LXA x3, 9 windows), street in progress
  (~19 min/run, end ~20:00). At its end the chain itself scores CODa e3 (coda_e3, all frames) + street mdp_e3 + vehicles e3.
- NOT done yet (pending, in this order):
  1. FRAMES=testing for the SINS runs: TAGS="LXI LXIr2 LXIr3 LXC LXCr2 LXCr3 LXA LXAr2 LXAr3" E=e3 FRAMES=testing bash eval/scripts/analysis/rescore_e2.sh
  2. DBX / MDET e3 all + testing on the 15 windows: E=e3 FRAMES=testing WINDOWS="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1 11_w1 11_w2 11_w3 12_w1 12_w2 12_w3"
     BASE="dynablox:/mnt/nas-imperatore/datasets_SINS/derived/baselines_out/dynabloxF_coda{c}.bag:DBX mdetector:/mnt/nas-imperatore/datasets_SINS/derived/baselines_out/mdetectorF_coda{c}.bag:MDET" bash eval/scripts/analysis/rescore_e2.sh
     + E=e3 BASE="dynablox mdetector" bash eval/scripts/analysis/coda_vehicle_e2.sh
  3. CODa/street A/B tables (agg_e2.py on coda_e3), commit results.
  4. Input audit (eval/diagnostics/input_audit: coverage_logs.py, param_dump.sh + param_compare.py, cam_chain.py, lab_cam.py).
     First lab_cam result (LUCAa 1950): mocap person inside a YOLO person box 98%, lag median 0 / p90 46 ms; projected
     1.0 m point ~0.4 box heights above the box centre (height reference to check: odom z = base_link, ground_height -0.3;
     online calibration puts the camera 0.19 m lower than the URDF).
  5. YOLO-3D association diagnosis (CODa first: still vehicles, two cameras, per-camera ByteTrack ids; then lab 1950).

## 2. A/B carrier + A on CODa (9 tuning windows) and street, x3, e3 all frames (20:27)
agg: `python3 eval/scripts/analysis/agg_e3.py LXI,LXC,LXA "" mdp_street_vjsye2i2pl,mdp_street_vjsye2i2pc,mdp_street_vjsye2i2pca`
(columns per seq 0 / 10 / 16; PD found / precision; vehicle recall = coda_vehicle_e3 dynamic_only)

| | MOTA moving 0 / 10 / 16 | MOTA all 0 / 10 / 16 | PD found / prec | vehicle rec | IDSW | lat med / p90 |
|---|---|---|---|---|---|---|
| LXI = I2P | 80.1 / 64.2 / 80.1 | 59.4 / 51.4 / 63.3 | 35.9 / 61.4 | 24.2 [22.7-26.2] | 200 | 98 / 151 |
| LXC = + carrier | 80.2 / 65.2 / 81.2 | 56.6 / 51.2 / 61.5 | 29.3 / 56.3 | 29.0 [24.1-34.3] | 162 | 93 / 154 |
| LXA = + carrier + A | 79.2 / 66.2 / 81.3 | 58.5 / 55.3 / 62.7 | 31.1 / 61.2 | 32.2 [23.0-41.0] | 150 | 96 / 169 |

Street (e3): MOTA | vehicle rec / prec | person rec / prec / MOTA
- I2P (i2pl): 50.1 [49.6-50.7] | 44.0 / 43.5 | 64.8 / 84.0 / 51.0
- + carrier: 50.4 [49.4-51.9] | 44.5 / 44.1 | 64.4 / 84.7 / 51.2
- + carrier + A: 51.0 [49.6-51.7] | 47.7 / 42.7 | 65.4 / 84.0 / 51.3
- street latency from lat_tracks reads -2 / 10 ms: the street measure is broken (not comparable), to check.

Reading:
- A (veto only for unclassified tracks) is the useful fix: seq 10 MOTA all +3.9 (51.4 -> 55.3), moving +2.0, vehicles
  +8 (24 -> 32), IDSW -50 (200 -> 150), street +0.9 MOTA / +3.7 vehicle recall.
- carrier ALONE costs on CODa: PD found 35.9 -> 29.3 and MOTA all seq 0 -2.8 / seq 16 -1.8 (fragments of a still object
  with a live carrier stay unclassified, as decided; on CODa the anchor was ALSO giving classes to legitimate pieces).
  With A the loss shrinks (seq 0 -0.9, seq 16 -0.6) but PD found stays -4.8.
- Net LXA vs I2P on the primary metric (MOTA all): -0.9 / +3.9 / -0.6 (seq 0 is noisy: 50-60 range across reps before).
- Lab: carrier is what fixes lab_u (see section 1). A trade-off to decide: carrier helps the lab, A helps CODa and street.

## 3. Input audit (rep 1 runs: LXA CODa 9 windows, street i2pca r1, lab LUCAa), eval/diagnostics/input_audit/
**Effective parameters** (param_dump.sh: launch started as in the runs, `ros2 param dump` of every node; param_compare.py):
- CODa coda_vjsye2i2pca: YOLO26s-seg, 9 classes (person, bicycle, car, motorbike, bus, truck, dog, cat, horse),
  bicycle:0.3, inference 1280, one YOLO per camera (front_camera + stereo_camera), semantic-seg node NOT running
  (single_yolo + mask), ground_model grid, floor_source camera, carrier on, veto-unclassified-only on, anchor ttl 5,
  corroboration_all on, inherit probation 0.5, range 25 m, calibration_icp NOT running (enable_calibration false).
- lab lab_uca: same YOLO model / classes / thresholds, inference 640, front_camera only, ground planes, range 15 m,
  calibration_icp running.
- street mdp_street_vjsye2i2pca: as CODa, front_camera only, inference 1280, grid, calibration_icp running.
- The only differences from the YAML are launch-set by design: camera_names, tracker yolo2d_topic_template ->
  /yolo_seg_track (mask + single_yolo), calibration_icp topics/frames/intrinsics from the camera's own topics.
  (param_compare also lists detection_yolo26.yaml values: that second model file is not launched; ignore.)

**Coverage** (coverage_logs.py, coverage_logs_17nov.txt): CODa 9/9 windows 0 annotated frames before the first / after
the last tracker output, tracker msgs = scans (0_w1: 588/600, max gap 0.30 s), no gap > 0.3 s. Street: 10929/10929, 16
gaps of 0.3-0.4 s. Lab: tracker = scans; 6-12 mocap frames per sequence lie after the last scan of the sensor bag (the
mocap recording is longer): they count as FN for EVERY method (small, common to all).

**Logs**: most WARN lines are yolo_refine diagnostics (ACCEPTED / no candidate / too low for its class) and class clears.
`Invalid frame ID "<camera>_refined"` on CODa (16-36 per run) is benign: with calibration off the tracker falls back to
the camera's optical frame ("FOV pose from frame '..._color_optical_frame'" logged). calibration_icp tf2 "Do not call
canTransform with a timeout" ERROR on lab/street: cosmetic (calibration converges, VALID). No TF failures, no dropped
scans, no queue warnings.

**Camera chain CODa** (cam_chain.py, + fallback to the run's /tf_static since the NAS window bags carry an empty one;
cam_chain_LXA_17nov.txt): YOLO-scan lag median -7..+6 ms, p90 42-47 ms (16_w1 stereo 0/0); YOLO outputs on 70-97% of
scans (ZED ~7.5 Hz); annotated pedestrians in the image inside a YOLO person box: 10_w1 100%, 10_w2 38%, 10_w3 53%,
10_w4 57%, 10_w5 40%, 16_w1 89% (seq 0 windows: no annotated pedestrian with >= 20 points in the image); median
offset from the box centre |du| <= 13 px, |dv| <= 17 px -> extrinsics and timing are right; the 38-57% on 10_w2-w5 is
YOLO missing people (crowds, small/far), not geometry.

**Camera chain lab** (lab_cam.py, LUCAa; lab_cam_17nov.txt; the indoor runs do not record /yolo_seg_track, not measured):
YOLO-scan lag median 0 ms, p90 45-46 ms on all 6. Mocap person in the image -> inside a YOLO person box: 1942 100%,
1947 100%, 1949 100%, 1950 98%. In 1945 and 1952 the person NEVER projects into the camera (median camera z -2.8 m:
behind the robot, which stands still) -> there SINS can only use LiDAR motion; it explains the ~27 FN every profile has
on 1952. Horizontal offset small (du -0.02..-0.21 box widths); the 1.0 m reference point lands 0.36-0.47 box heights
above the box centre: odom z = base_link (ground_height -0.3), so the point is ~1.3 m above the floor plus a camera
height difference (the online calibration puts the camera 0.19 m below the URDF) -> a height-reference effect in this
check, not a misalignment (98-100% inside).

## 4. YOLO 2D <-> 3D association diagnosis, CODa (eval/diagnostics/yolo_assoc/, LXA rep 1, 9 tuning windows; measure only)
yolo_assoc.py: class-loss events (published class at tick i-1, none at i, track alive) and the 3-tick decay streak
checked per camera (front ZED + stereo cam0; 16_w1 stereo only) with the track box projected; ByteTrack ids per camera.
Raw: coda_LXA_17nov.txt, yolo_assoc_rows.csv.

| class | a: YOLO box of the same class covers it, not associated | b: occluded by a nearer track / truncated by the border | c: visible, no YOLO | total |
|---|---|---|---|---|
| person | 45 | 31 | 39 | 115 |
| bicycle | 13 | 0 | 4 | 17 |
| truck | 16 | 0 | 1 | 17 |
| bus | 2 | 0 | 1 | 3 |
| car | 0 | 2 | 0 | 2 |
| all | **76 (49%)** | **33 (21%)** | 45 (29%) | 154 |

- Losses with a known previous covering 2D instance (camera, id): 128; that same (camera, id) still published by its
  camera during the streak: 76 (59%) -> the class was dropped while YOLO was still tracking the same instance.
- Vehicles: 16 of the 17 truck losses and 13 of 17 bicycle losses are type a (YOLO sees them, association fails).
- What-if over the 1932 unclassified ticks that follow the losses (until the class returns / track ends, max 50):
  kept by (3) keep-while-the-same-(camera,id)-is-alive 192 (10%), by (4) evidence-only decay (occluded/truncated/not
  in view) 701 (36%), by either 893 (46%). (3) as measured is per single (camera, id); a per-camera version that
  accepts any camera keeping its own id would keep more.
- Multi-camera (windows 0/10, ZED + stereo): ticks of classified tracks covered by a same-class YOLO box in 2 cameras
  2685, in 1 camera 2256 -> ~54% of the covered ticks the object is seen by both cameras. Along the tracks the covering
  (camera, id) changed 392 times by a camera switch vs 190 times by a new id in the same camera: two thirds of the
  2D-identity changes are only "the other camera now sees it" -> with the ByteTrack id compared without its camera
  (detectionYoloTrackId / last_yolo_track_id) these read as an identity change. Confirms the peer's concern (a).
- Not yet measured: class conflicts between cameras on the same tick, double counting of class votes, lab 1950 (one
  camera only there).

## 5. e3 SINS testing frames + Dynablox / M-detector e3 (all + testing, 15 windows) + vehicles e3 (done 21:xx)
`python3 eval/scripts/analysis/cmp_e3.py <coda_e3 | coda_e3/test> LXI,LXIr2,LXIr3 LXC,... LXA,... DBX MDET`
(MOTA all annotated agents / moving, pooled per sequence; SINS = mean of 3 reps; held-out 11/12 not run for LX*)

| | seq 0 all / moving | seq 10 | seq 16 | seq 11 | seq 12 |
|---|---|---|---|---|---|
| LXI (I2P), all frames | 59.4 / 80.1 | 51.4 / 64.2 | 63.3 / 80.1 | - | - |
| LXA (+carrier +A), all frames | 58.5 / 79.2 | 55.3 / 66.2 | 62.7 / 81.3 | - | - |
| Dynablox, all frames | -284.2 / -527.8 | -74.9 / -88.6 | 38.8 / 50.9 | 10.7 / 4.3 | -181.0 / -198.5 |
| M-detector, all frames | -388.6 / -739.9 | -59.5 / -69.1 | -21.7 / -35.5 | -61.1 / -89.2 | -90.5 / -98.2 |
| LXI, testing frames | 58.0 / 79.9 | 51.2 / 62.5 | 60.0 / 79.9 | - | - |
| LXA, testing frames | 56.5 / 80.7 | 55.7 / 65.2 | 60.1 / 81.5 | - | - |
| Dynablox, testing | -286.6 / -519.5 | -92.2 / -104.5 | 30.1 / 38.4 | 17.0 / 15.0 | -181.3 / -196.4 |
| M-detector, testing | -435.3 / -807.8 | -63.3 / -70.9 | -16.9 / -32.2 | -63.0 / -88.4 | -72.3 / -78.9 |

Files: coda_e3/{DBX,MDET}_<w>.json, coda_e3/test/..., coda_vehicle_e3/{dynablox,mdetector}_<w>.json (tuning vehicle
windows). On testing frames LXA vs I2P: seq 10 +4.5, seq 0 -1.5, seq 16 +0.1 (MOTA all).
Queue from the laptop session: done, except the lab part of the YOLO-3D diagnosis and the multi-camera class-conflict
count (section 4). Nothing else launched.

## 6. S1+S2 (eval/PIPELINE.md) launched 18/11 ~21:40 as one chain (s12_chain.sh), sins branch yolo-assoc 43768e1
New switches (all default off, counters + cost in the 50-tick log): track_yolo_id_per_camera (M; dbscan passes the id's
camera), track_class_keep_while_2d_alive (P3), track_class_decay_visible_only (P4), track_vehicle_extent_prior (P5);
P2 = the existing yolo_refine_merge_fragments. Smoke test 10_w4 (all on): no crash, check cost 0.012 ms median.
Arms, CODa 9 windows + street, x3 alternated: S0 = R0 (I2P+carrier+A) / SA = I2P+A without carrier / SM = R0+M /
SMP = R0+M+P3+P4 / SP2 = +P2 / SV = +P2+P5; scored e3 all + testing + vehicles; then lab regression lab_uca vs
lab_ucamv x3. Expected end ~09:00 on 19/11. Then S4 (ground), S5 (640 vs 1280).

## 7. S1+S2 results (s12_chain.sh, ended 19/11 08:30), e3, x3 in one chain
CODa, MOTA all / moving per seq (pooled windows, mean of 3 reps; `cmp_e3.py`), + agg_e3.py columns:

| arm | all frames 0 / 10 / 16 | testing frames 0 / 10 / 16 | PD found / prec | vehicle rec | IDSW | lat med / p90 |
|---|---|---|---|---|---|---|
| S0 = R0 (I2P+carrier+A) | 55.2/73.3, 51.3/62.5, 62.2/78.4 | 53.6/74.2, 50.6/60.1, 59.3/78.9 | 35.3 / 58.9 | 28.8 | 211 | 79 / 154 |
| SA = I2P+A, no carrier | 53.1/73.3, 47.6/63.2, 60.7/79.3 | 52.3/74.2, 48.0/61.9, 57.4/78.8 | 32.8 / 52.2 | 28.2 | 238 | 94 / 144 |
| SM = R0+M | **60.9/76.7**, 49.4/63.2, 61.5/79.1 | **58.6/76.3**, 49.6/61.0, 58.1/78.1 | 32.3 / 58.6 | 25.5 | **190** | 100 / 144 |
| SMP = +P3+P4 | 52.1/70.9, 46.8/62.4, 62.6/80.3 | 48.6/69.5, 46.2/60.9, 58.2/78.8 | 34.9 / 52.1 | **35.4** | 209 | 82 / 150 |
| SP2 = +P2 | 51.7/73.7, 47.8/62.6, 62.1/78.3 | 47.8/74.7, 47.0/61.1, 59.4/78.0 | 38.4 / 54.0 | 30.5 | 241 | 79 / 151 |
| SV = +P2+P5 | 45.4/73.7, 50.3/62.4, 59.8/77.7 | 41.2/76.8, 46.7/58.9, 55.7/76.5 | 35.2 / 51.8 | 31.1 | 287 | 80 / 143 |

Street (e3): MOTA | vehicle rec / prec | person rec / prec / MOTA
- S0 52.4 [52.2-52.5] | 49.2 / 44.6 | 65.1 / 85.6 / 52.8
- SA 51.4 | 50.2 / 43.7 | 65.2 / 84.5 / 51.5
- SM 51.1 | 49.2 / 43.7 | 64.9 / 84.4 / 51.2
- SMP 52.0 | 51.6 / 45.1 | 64.9 / 84.9 / 51.9
- SP2 51.1 | 49.9 / 44.3 | 64.6 / 84.4 / 51.1
- SV 46.1 [43.6-47.5] | 34.3 / 29.8 | 64.9 / 81.2 / 48.3

Lab regression (lab_s12, MOTA full a/b/c): lab_uca 95.3 / 95.0 / 96.0 (FN 100/137/88); lab_ucamv 96.3 / 90.6 / 94.3
(FN 78/240/137) -> no clear regression beyond the known intermittent standing-person loss (b run).

Counters (10_w4, last 50-tick log, totals): SM per-camera id new-camera 106 / same 866 / changed 33; SMP kept by a live
2D instance 168 ticks, decay skipped as hidden 285; SV vehicle boxes extended 206.

Reading:
- Chain-to-chain drift is large: R0 in this chain scores seq 10 51.3 (all) vs 55.3 in the 17/11 carrier chain (same
  profile, same build behaviour). Only within-chain comparisons are valid.
- No new switch beats R0 consistently. SM (per-camera id) is the only candidate: seq 0 +5.7 all / +3.4 moving (testing
  +5.0 / +2.1), IDSW -21, but seq 10 -1.9 and seq 16 -0.7 (testing -1.0 / -1.2), street -1.3. Mixed, inside the noise
  of seq 10/16; seq 0 is the noisiest sequence.
- P3+P4 (SMP): vehicles +6.6 recall and street vehicles +2.4, but MOTA all -3/-4.5 on seq 0/10: keeping the class
  longer keeps more PD boxes that do not match (PD precision 58.9 -> 52.1).
- P2: neutral to slightly worse. P5 (vehicle extent prior): clearly harmful (street vehicle recall 49 -> 34, precision
  45 -> 30; CODa seq 0 -6): the extended centre moves past the 1 m match gate. Drop P5.
- SA (no carrier) is below R0 here on all three seqs and the street: R0 stays the reference.
- Proposal: keep R0; optional confirm-run R0 vs R0+M with more reps (x5) if M is wanted; P3/P4/P2/P5 stay off.

## 8. S4 ground test results (s4_ground.sh, 08:33 -> 13:35), e3, x3 in one chain
Arms on R0: G0 = grid (pcag), GL = planes with floor from the raw LiDAR (pcapl, floor_source lidar), GC = planes with floor
from cameras (pcapc). Note: G0 rep1 of 0_w1 was not run (an older G0_w1.json had the same name, so lab_local skipped it):
G0 on 0_w1 is x2.

| MOTA all / moving | 0 | 10 | 16 | 0 testing | 10 testing | 16 testing | PD prec | CODa veh rec | IDSW |
|---|---|---|---|---|---|---|---|---|---|
| G0 grid       | 58.1 / 75.4 | 48.4 / 62.3 | 61.4 / 79.9 | 58.2 / 77.0 | 48.8 / 60.1 | 57.3 / 78.0 | 30.8 / 57.3 | 35.0 | 207 |
| GL lidar floor| 58.6 / 68.1 | 50.7 / 63.9 | 61.4 / 78.6 | 56.8 / 69.0 | 50.3 / 63.2 | 57.9 / 77.2 | 32.2 / 58.5 | 35.6 | 218 |
| GC camera floor| 51.0 / 71.4 | 47.4 / 57.7 | 39.1 / 50.2 | 50.7 / 72.9 | 47.1 / 55.6 | 37.4 / 50.7 | 20.3 / 51.5 | 24.9 | 121 |

Street (x3): MOTA G0 50.6 [50.1-51.6], GL 52.0 [50.7-53.0], GC 54.5 [51.7-56.3]; persons MOTA 50.9 / 53.7 / 55.2;
vehicles recall 47.2 / 42.6 / 49.2, precision 42.6 / 32.5 / 39.5.
Floor-from-LiDAR cost: CODa 4-8 ms median, p90 6-12 ms per scan (plane found 47-50/50); street 2.3 ms median.
Latency CODa median/p90: G0 79/126, GL 78/105, GC 94/127 ms. Street latency still reads -1..-3 ms (broken measure, to fix before S6).

Reading:
- GC (camera floor) is clearly worse on CODa (seq 16 -22 MOTA all, vehicles -10): out. Its street gain (+3.9) does not transfer.
- GL: +2.3 on seq 10 all (+1.5 testing), flat on 16, street +1.4 (persons +2.8, but vehicle precision -10). On seq 0
  moving it loses 7 points: on 0_w1 the FP on moving people doubles (~80 -> 170-200/min) and IDSW rises (45 -> 70-100);
  0_w2/0_w3 are within noise. Not a clean win: GL is not adopted as the default; worth a look at 0_w1 (what the
  LiDAR plane keeps that the grid removes) only if the ground becomes the gap.
- Grid (R0) stays the reference.

## 9. P5 (vehicle extent prior) bug check (eval/diagnostics/yolo_assoc/p5_check.py), 18/11 afternoon
The S1+S2 arms were cumulative (SV = M+P3+P4+P2+P5), so P5 alone = SP2 (pcamp) vs SV (pcamv), same chain, rep1.
GT vehicles matched to a published obstacle within 3 m; radial error = (published - GT centre) on the ray robot -> GT,
negative = short of the sensor.

| | paired | radial shift (P5 - ref) | moved away / towards sensor | centre < 1 m ref -> P5 | end-on radial ref -> P5 | end-on ray extent ref / P5 / GT |
|---|---|---|---|---|---|---|
| CODa 10_w1 | 329 | +1.56 m | 84% / 6% | 47% -> 60% | -0.84 -> +0.46 | 1.06 / 6.90 / 5.85 |
| CODa 10_w4 | 160 | +0.32 m | 51% / 9% | 48% -> 62% | -0.70 -> -0.12 | 0.74 / 1.98 / 5.54 |
| street r1 | 772 | +0.61 m | 81% / 6% | 90% -> 58% | +0.25 -> +0.77 | 1.16 / 1.90 / 3.14 |

- No sign or axis error: the centre moves away from the sensor along the ray, and the extended axis is the one on the ray
  (length end-on, width side-on). On CODa end-on vehicles (OS1-128) it does what it should: centres ~0.8 m short come
  to the GT (end-on < 1 m 50 -> 72-83%); on 10_w1 trucks get the 6.9 m prior (GT 5.85 m) and overshoot a bit.
- On the street the reference centres are NOT short of the sensor (radial +0.2 m median, 90% already within 1 m): the
  vehicles are mostly side-on (711/772) and already centred on the GT, so the +0.6 m push overshoots past the 1 m gate
  (90 -> 58%; street vehicle recall 49.9 -> 34.3, MOTA 51.1 -> 46.1). The prior's premise (only the near face is seen,
  centre short by half the hidden depth) holds on CODa end-on but not on the street sequence.
- Net on CODa (SP2 -> SV): vehicle recall 30.5 -> 31.1 (noise), seq 0 MOTA all 51.7 -> 45.4, IDSW 241 -> 287.
- Verdict: not a bug, P5 stays off (no extra R0+P5 arm in S5).

## 10. S5 (YOLO 640 vs 1280) + M confirmation (s5m_chain.sh, ended 18/11 21:18), e3, one chain
Y0 = R0 (coda_vjsye2i2pca / street pcay), YM = R0+M (per-camera YOLO identity, pcm / pcmy), Y6 = R0 with YOLO
inference_size 640 (pca6). x3 alternated on the 9 tuning windows + street; YM and Y0 reps 4-5 on seq 10, 16 and street (x5).

CODa MOTA all / moving (cmp_e3.py), x3:

| arm | all frames 0 / 10 / 16 | testing frames 0 / 10 / 16 | PD found / prec | vehicle rec | IDSW | lat med / p90 |
|---|---|---|---|---|---|---|
| Y0 = R0 | 59.6/77.0, 49.3/61.5, 58.5/73.6 | 58.5/78.6, 48.4/59.2, 53.7/71.3 | 33.1 / 58.3 | 23.2 | 329 | 86 / 126 |
| YM = R0+M | 57.4/77.3, 49.5/61.5, 59.4/75.9 | 55.9/79.9, 48.6/58.7, 54.5/73.7 | 32.2 / 55.2 | 28.4 | 258 | 92 / 130 |
| Y6 = 640 | 56.4/75.9, 50.6/62.8, 57.5/77.7 | 55.3/77.6, 50.0/61.1, 52.6/75.5 | 27.5 / 52.1 | 30.9 | 265 | 86 / 130 |

x5 on seq 10 / 16 (all, testing): Y0 50.5 / 59.6 (49.6 / 55.4), YM 50.3 / 60.7 (49.6 / 56.5).
Street e3 x3 (moving MOTA | veh rec / prec | person rec / prec / MOTA): Y0 52.7 | 50.7 / 45.6 | 65.1 / 85.6 / 52.8;
YM 52.2 | 50.5 / 44.7 | 65.4 / 85.0 / 52.3; Y6 51.8 | 50.8 / 45.7 | 64.5 / 85.1 / 51.7.
Street x5 (merged MOTA all / moving): Y0 43.9±0.9 / 52.4, YM 43.8±0.8 / 52.1.

Reading:
- M: neutral. x5 on seq 10 identical (testing 49.6 = 49.6), seq 16 +1.1 (all and testing), street -0.1; seq 0 (x3) now
  -2.2 all / -2.6 testing, opposite sign to the S1 chain (+5.7): seq 0 swings are noise. Fewer IDSW (329 -> 258) and
  vehicle recall +5, but no MOTA gain on the native metric -> M stays off.
- YOLO 640: no latency gain on this PC (median 86 ms both), PD found -5.6 / precision -6, seq 0 -3.2 and street -0.9;
  seq 10 +1.3 only. 1280 stays.
- Street latency still reads ~0 ms (sim-clock issue, open).

## 11. Night 18-19/11: P5b, lab grid ground, motion-threshold sensitivity (after_s5m.sh, ended 03:48)
sins p5b-heading (P5b/P6/P7 code, all default off) built OK at 21:19.

P5b (heading-gated vehicle extent prior), x3 alternated, Z0 = R0 / ZH = R0+P5b:

| arm | all frames 0 / 10 / 16 | testing frames 0 / 10 / 16 | PD found / prec | vehicle rec | IDSW | lat med / p90 |
|---|---|---|---|---|---|---|
| Z0 = R0 | 59.8/77.7, 49.5/61.8, 57.7/73.3 | 56.9/79.4, 48.9/59.8, 52.3/70.2 | 32.5 / 56.6 | 29.7 | 310 | 93 / 151 |
| ZH = +P5b | 59.6/78.4, 49.7/63.6, 57.1/73.0 | 58.3/80.5, 47.8/61.4, 51.5/68.9 | 33.0 / 55.7 | 32.6 | 316 | 88 / 150 |

Street e3 (moving MOTA | veh rec / prec | person rec / prec / MOTA): Z0 51.0 [47.7-52.8] | 48.3 / 43.8 | 65.2 / 84.1 / 51.3;
ZH 49.6 [48.2-51.0] | 44.5 / 42.8 | 64.1 / 84.3 / 50.5. (Z0 r3 is a low outlier: 630 vehicle TP vs 780 in r1/r2.)
-> P5b: CODa all-frames flat (-0.2/+0.2/-0.6), testing +1.4/-1.1/-0.8, vehicle recall +2.9; street -1.4 and vehicle
recall -3.8 on all three reps. Not a winner: no extent prior in the P6/P7 chain (arms R0 / +P6 / +P6+P7).

Lab ground (lab_ab x3 on the 6 Qualisys sequences, pooled), LZ0 = lab_uca (floor planes) / LZG = lab_ucag (grid):
- MOTA full: LZ0 94.3 / 95.0 / 94.5, LZG 96.9 / 96.7 / 92.5 (c: FN 212, the known intermittent standing-person loss).
- MOTA dynamic only: LZ0 89.4 / 91.3 / 90.8, LZG 88.3 / 89.0 / 88.9 (FN 63-76 -> 93-100, dyn recall 94.6 -> 92.7).
-> The grid has no clear lab regression on full MOTA (fewer standing-person FN) but loses ~2 points on the moving
people. Lab keeps its planes; CODa and street keep the grid (S4).

Motion-threshold sensitivity (rescore_dyn.sh, CODa e3, R0 = Y0 x3 of the S5 chain; Dynablox / M-detector from baselines_out),
MOTA all / moving, all frames (testing frames in brackets for R0):
- 0.2 m/s: R0 58.5/71.1, 49.1/60.7, 57.9/71.2 (56.6/74.6, 48.4/58.9, 52.8/67.8); Dynablox -279 / -75 / 38.3, held-out 11 10.8,
  12 -177; M-detector -382 / -59 / -21, 11 -57, 12 -89.
- 0.3 m/s (default): R0 59.6/77.0, 49.3/61.5, 58.5/73.6 (58.5/78.6, 48.4/59.2, 53.7/71.3).
- 0.5 m/s: R0 59.2/79.2, 49.4/62.0, 58.8/74.6 (57.2/77.9, 48.4/59.3, 53.9/72.6); Dynablox -293 / -75 / 38.8, 11 9.7, 12 -188;
  M-detector -398 / -60 / -22, 11 -65, 12 -94.
-> R0 MOTA all moves at most 1.9 points across 0.2-0.5 m/s; the ranking vs Dynablox / M-detector does not change at any
threshold (they stay negative except Dynablox on seq 16 and 11, still 20+ points below R0).

Next: P6/P7 chain (p67_chain.sh) started 03:55: X0 = R0 / XL = +P6 / XS = +P6+P7, CODa 9 windows + street x3, lab
LX0 lab_uca / LXS lab_ucals x3, then e3 all + testing + vehicles.

## 12. P6 / P7 (p67_chain.sh, 19/11 03:55-08:44), sins p5b-heading, x3 alternated in one chain
X0 = R0 / XL = R0+P6 (track_vehicle_lshape) / XS = R0+P6+P7 (track_shape_memory). P5 and P5b both lost -> no extent prior arm.

| arm | all frames 0 / 10 / 16 | testing frames 0 / 10 / 16 | PD found / prec | moving veh rec | IDSW | lat med / p90 |
|---|---|---|---|---|---|---|
| X0 = R0 | **60.6**/75.7, **50.9**/61.6, 59.2/76.6 | **60.3**/79.2, **50.9**/59.1, 54.5/74.9 | 31.0 / 58.5 | 25.8 | 289 | 79 / 117 |
| XL = +P6 | 57.7/73.4, 48.9/60.6, 59.4/76.4 | 56.9/76.8, 48.7/57.6, 54.8/74.6 | 31.7 / 56.3 | **39.1** | 287 | 79 / 111 |
| XS = +P6+P7 | 58.2/75.0, 48.6/60.1, 57.8/74.0 | 58.3/76.8, 47.1/57.5, 52.2/70.8 | 33.1 / 58.2 | 34.8 | 372 | 79 / 106 |

Pooled counts, all frames (3 reps): XL vs X0 TP +51 / +5 / +33 on seq 0 / 10 / 16, but FP +250 / +203 / +8 -> the loss is
extra false positives, not missed objects. Vehicle-only (full) seq 10: TP 736 -> 751, FP 3035 -> 3237, IDSW 49 -> 109.
Street e3 (moving MOTA | veh rec / prec | person MOTA): X0 51.9 | 49.7 / 44.1 | 52.1; XL INVALID (see 13) [52.4 | 49.2 / 44.6 | 52.8];
XS 50.7 | 48.6 / 42.9 | 51.0.
Lab (lab_p67, MOTA full / dynamic only, a b c): LX0 94.5 93.7 92.8 / 87.0 86.4 88.4; LXS 96.5 92.9 89.4 / 88.4 86.4 87.7
(LXS c: FN 289, the known intermittent standing-person loss) -> no evident lab regression.

Reading:
- P6 raises moving-vehicle recall a lot (+13) but costs 2-3 MOTA all points on seq 0 and 10 (testing -3.4 / -2.2)
  through extra FP; flat on seq 16. Street not measured (see 13, re-run p6street_chain.sh). Not adopted on CODa.
- P7 on top of P6: worse on 10 and 16 (testing -3.8 / -2.3 vs R0), IDSW +83, street -1.2. Not adopted.
- Vehicle box work (P5, P5b, P6, P7) is closed with no winner: R0 stays the reference for S6.
- Open question for P6 only: where the extra FP come from (re-centred/re-oriented boxes double-matching, or class
  carried to non-vehicle clusters). A per-cluster FP diff on seq 0/10 would tell; not run.

## 13. Corrections 19/11: P6 street arm, street latency
- P6 street arm invalid: the street profile name `mdp_street_vjsye2i2pcal` already existed (an R0 re-run of the 18/11
  S1+S2 chain, commit 1547030); its run bags had been archived to the NAS but the `.done` files stayed, so run_street.sh
  skipped the P6 runs and the old R0 runs were scored as "XL". The CODa XL runs are valid (fresh tags, run with the
  P6 profile then named coda_vjsye2i2pcal, now kept as coda_vjsye2i2pcp6). The pcal profiles are restored to their
  original content (R0 re-run). Other street arms checked: pcax, pcals, pcaz, pcah all run on 18-19/11.
  Re-run started 19/11 ~09:15: p6street_chain.sh, street x3 alternated pcaw (R0) / pcp6 (R0+P6).
- Street latency (open since S4): not a pipeline bug. On the street the sim clock of `ros2 bag play --clock` runs
  ~8.5 ms BEHIND the scan stamps (preprocessing "scan age at processing start" median -8.5 ms; CODa -1 ms), and the
  street scans are small (VLP-16: 29k raw -> 2.3k points after crop, preprocessing 2.7 ms vs 21.5 ms on CODa's 25k), so
  recorded - stamp read ~ -2 ms. lat_tracks.py now adds back a negative median scan age (not physical: a scan cannot be
  processed before it was taken) from <run>_logs/det.log, and prints the raw value too. Street track latency corrected:
  median 6-7 ms, p90 17-19 ms (pcax, pcals, pcay x3). CODa unchanged (offset +0.5 ms; X0 0_w1 78 / 176 ms).
  The YOLO path on the street is 171 ms behind the scan stamp (recorded - stamp of the detections), but the tracker does
  not wait for it (late YOLO leaves are class-only, 1631 in r1 log), so it does not add to the track latency.

## 14. 19/11 13:17: order changed by the user (via the laptop): leaf/size/speed chain now
- p6street_chain.sh stopped at 13:15 (container processes killed by PID + replay cleanup.sh): done pcaw r1-r2, pcp6 r1;
  pcp6_r2 interrupted (no .done; bag left on disk, not deleted: deletion needs the user's own OK). Not rerun: P6 is
  rejected on CODa and the connected leaf changes the vehicle boxes upstream. P6 FP diagnosis (p6_fp.py) skipped.
- leafc_then_b1.sh started 13:17: sins leaf-connected aebd06c built OK, first run Q0 w1 13:19. Q0/QC/QB/QS x3 on CODa
  9 windows + street (pcaq/pcalc/pcalcb/pcalcbs), lab LQ0/LQC/LQS x3 (lab_leafc), e3 rescore; then B1 street
  (eval/baselines/street_baselines.sh). Expected end: chain ~01:30 on 20/11, B1 ~03:00.

## 15. LEAFC (leaf/size/speed, 19/11 13:17-21:24) + B1 street baselines (21:25-22:09)
sins leaf-connected aebd06c. Cumulative arms x3 alternated: Q0 = R0 / QC = + connected mask leaf / QB = + cluster size
limit = bus / QS = + association speed gate 15 m/s. CODa MOTA all / moving (cmp_e3.py), 9 tuning windows:

| arm | all frames 0 / 10 / 16 | testing frames 0 / 10 / 16 | PD found / prec | moving veh rec | IDSW |
|---|---|---|---|---|---|
| Q0 = R0 | 61.5/74.9, 47.6/60.7, 59.6/76.3 | **60.8**/76.6, **47.5**/57.0, 54.6/73.3 | 30.5 / 56.8 | 32.8 | 262 |
| QC = +LC | 54.9/76.1, 48.3/60.9, 59.9/74.2 | 51.0/76.6, 46.6/58.3, 55.0/70.7 | 34.3 / 58.0 | 37.4 | 298 |
| QB = +LC+size | 61.3/76.8, 47.5/60.1, 60.2/74.6 | 58.8/77.6, 45.9/56.2, 54.8/72.0 | 34.7 / 56.6 | 41.0 | 277 |
| QS = +LC+size+speed | 61.8/78.2, 46.2/60.2, 59.1/73.3 | 58.0/79.2, 44.6/57.5, 54.3/70.4 | 34.7 / 56.4 | 42.4 | 299 |

Testing MOTA all per rep (r1/r2/r3), seq 0 | 10 | 16:
Q0 59.5/58.2/64.7 | 48.7/46.5/47.3 | 57.3/53.6/52.9; QC 55.2/51.7/46.1 | 49.5/47.7/42.6 | 53.4/55.8/55.7;
QB 52.2/62.1/62.1 | 46.0/43.9/47.7 | 54.5/54.1/55.9; QS 50.9/61.2/62.1 | 44.5/44.3/45.1 | 54.0/54.7/54.1.
Street e3 (moving MOTA | veh rec / prec | person MOTA): Q0 (pcaq) 52.5 [50.8-53.4] | 49.9 / 44.9 | 52.7; QC 52.2 | 50.7 / 44.9 |
52.3; QB 51.6 | 48.2 / 44.4 | 52.0; QS 49.9 | 44.6 / 41.3 | 50.6.
Lab (lab_leafc, MOTA full / dynamic only, a b c): LQ0 94.0 96.4 86.6 / 86.1 88.7 89.7; LQC 91.1 94.9 90.5 / 89.7 88.5 86.7;
LQS 96.6 92.8 93.7 / 89.3 86.7 86.1 -> means full 92.3 / 92.2 / 94.4, dynamic 88.2 / 88.3 / 87.4: no clear regression.
Leaf counters (QC): points of the mask kept 96-99% (was the 0.3 m depth slice), 0.09-0.12 ms per leaf; CODa track
latency median 100 / p90 125 ms in all four arms, street 7 / 19 ms (corrected clock).
People next to walls: the lab (persons beside walls and furniture) shows no regression (LQC dynamic 88.3 vs 88.2); no
per-person size log exists, so this is the only check made.

Pre-registered rule (testing MOTA all better on >= 2 of 3 seqs by more than the rep spread, no seq -1, street not worse):
- QC: 0 -9.8, 10 -0.9, 16 +0.4 -> fails. QB: -2.0, -1.6, +0.2 -> fails. QS: -2.8, -2.9, -0.3 -> fails. Street: none better.
- No LEAFC winner: R0 (Q0) stays the reference. The connected leaf does what it should for vehicles (moving vehicle recall
  32.8 -> 37.4, +size cap 41.0, +speed 42.4) but MOTA all does not follow; QC alone loses 10 points on seq 0 testing
  (r3 46.1), recovered when the size cap is added (QB): a connected leaf larger than 6 m was dropped whole by the old cap.

B1, street (eval/baselines/street_baselines.sh; lab VLP-16 configs, street extrinsic z 0.652, e3, range 15 m):

| method | MOTA all | moving MOTA | recall all | FP | IDSW | person MOTA all | vehicle MOTA all |
|---|---|---|---|---|---|---|---|
| SINS R0 (pcaq x3) | 43.7 | 52.5 | 65.5 | - | - | 42.3* | -92* |
| Dynablox | 20.5 | 17.8 | 65.3 | 3866 | 982 | 21.1 | -131.5 |
| M-detector | -195.5 | -203.3 | 95.0 | 21435 | 10037 | -229.5 | -1430 |
(* person / vehicle views of SINS from section 10, x5 Y0.) The robot is still on the kerb: M-detector flags most points
of moving and nearby still objects, Dynablox has no identity (IDF1 9%).

## 16. Error decomposition on LEAFC (eval/diagnostics/err_decomp.py, laptop script; run 19/11 22:09-~23:30)
Q0/QC/QB/QS, r1-r3 pooled, 9 tuning windows, all frames then testing frames. EMMC call skipped (CSVs not on the lab PC).
Full output: eval/diagnostics/err_decomp_leafc.txt
```
===== Q0 r1-r3, frames all
runs: ['bags/coda/runs/Q0_v2_coda{c}', 'bags/coda/runs/Q0r2_v2_coda{c}', 'bags/coda/runs/Q0r3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: all

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons    26772  TP@1m  81.4%  only@2m   0.4%  missed  18.2%
  vehicles    2097  TP@1m  39.5%  only@2m  12.2%  missed  48.3%
  bikes       8940  TP@1m  33.9%  only@2m   1.1%  missed  65.0%
  other        429  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 3914
  near persons      884: offset 178, piece 345, duplicate 9, near 238, ghost 114
  near vehicles     904: offset 284, piece 329, duplicate 2, near 289, ghost 0
  near bikes        175: offset 33, piece 74, duplicate 0, near 3, ghost 65
  near other          3: offset 0, piece 0, duplicate 0, near 3, ghost 0
  near none        1948: offset 0, piece 3, duplicate 2, near 50, ghost 1893
===== QC r1-r3, frames all
runs: ['bags/coda/runs/QC_v2_coda{c}', 'bags/coda/runs/QCr2_v2_coda{c}', 'bags/coda/runs/QCr3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: all

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons    26772  TP@1m  81.7%  only@2m   0.4%  missed  17.9%
  vehicles    2097  TP@1m  50.0%  only@2m  13.1%  missed  36.9%
  bikes       8940  TP@1m  36.5%  only@2m   1.6%  missed  61.9%
  other        429  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 4435
  near persons     1165: offset 233, piece 495, duplicate 1, near 236, ghost 200
  near vehicles     967: offset 319, piece 389, duplicate 2, near 257, ghost 0
  near bikes        127: offset 30, piece 15, duplicate 0, near 2, ghost 80
  near other          3: offset 0, piece 0, duplicate 0, near 3, ghost 0
  near none        2173: offset 0, piece 0, duplicate 18, near 33, ghost 2122
===== QB r1-r3, frames all
runs: ['bags/coda/runs/QB_v2_coda{c}', 'bags/coda/runs/QBr2_v2_coda{c}', 'bags/coda/runs/QBr3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: all

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons    26772  TP@1m  82.1%  only@2m   0.4%  missed  17.4%
  vehicles    2097  TP@1m  52.2%  only@2m  14.0%  missed  33.8%
  bikes       8940  TP@1m  37.6%  only@2m   1.5%  missed  60.9%
  other        429  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 4530
  near persons     1154: offset 222, piece 465, duplicate 1, near 243, ghost 223
  near vehicles    1102: offset 348, piece 484, duplicate 0, near 270, ghost 0
  near bikes        151: offset 34, piece 37, duplicate 0, near 3, ghost 77
  near none        2123: offset 0, piece 0, duplicate 14, near 44, ghost 2065
===== QS r1-r3, frames all
runs: ['bags/coda/runs/QS_v2_coda{c}', 'bags/coda/runs/QSr2_v2_coda{c}', 'bags/coda/runs/QSr3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: all

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons    26772  TP@1m  81.6%  only@2m   0.3%  missed  18.1%
  vehicles    2097  TP@1m  54.0%  only@2m  13.9%  missed  32.1%
  bikes       8940  TP@1m  37.3%  only@2m   1.5%  missed  61.3%
  other        429  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 4713
  near persons     1204: offset 194, piece 505, duplicate 4, near 283, ghost 218
  near vehicles    1171: offset 363, piece 580, duplicate 1, near 227, ghost 0
  near bikes        133: offset 21, piece 40, duplicate 2, near 5, ghost 65
  near other          3: offset 0, piece 0, duplicate 0, near 3, ghost 0
  near none        2202: offset 0, piece 0, duplicate 22, near 38, ghost 2142
===== Q0 r1-r3, frames testing
runs: ['bags/coda/runs/Q0_v2_coda{c}', 'bags/coda/runs/Q0r2_v2_coda{c}', 'bags/coda/runs/Q0r3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: testing

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons     3612  TP@1m  81.7%  only@2m   0.4%  missed  17.9%
  vehicles     306  TP@1m  44.8%  only@2m  11.8%  missed  43.5%
  bikes       1239  TP@1m  29.0%  only@2m   1.0%  missed  70.1%
  other         69  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 599
  near persons      142: offset 21, piece 75, duplicate 0, near 28, ghost 18
  near vehicles     124: offset 42, piece 46, duplicate 0, near 36, ghost 0
  near bikes         38: offset 5, piece 10, duplicate 0, near 1, ghost 22
  near none         295: offset 0, piece 0, duplicate 0, near 5, ghost 290
===== QC r1-r3, frames testing
runs: ['bags/coda/runs/QC_v2_coda{c}', 'bags/coda/runs/QCr2_v2_coda{c}', 'bags/coda/runs/QCr3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: testing

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons     3612  TP@1m  82.4%  only@2m   0.5%  missed  17.1%
  vehicles     306  TP@1m  54.6%  only@2m  12.7%  missed  32.7%
  bikes       1239  TP@1m  31.0%  only@2m   1.5%  missed  67.6%
  other         69  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 673
  near persons      191: offset 32, piece 102, duplicate 0, near 29, ghost 28
  near vehicles     128: offset 44, piece 49, duplicate 0, near 35, ghost 0
  near bikes         26: offset 6, piece 1, duplicate 0, near 0, ghost 19
  near none         328: offset 0, piece 0, duplicate 2, near 3, ghost 323
===== QB r1-r3, frames testing
runs: ['bags/coda/runs/QB_v2_coda{c}', 'bags/coda/runs/QBr2_v2_coda{c}', 'bags/coda/runs/QBr3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: testing

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons     3612  TP@1m  82.8%  only@2m   0.6%  missed  16.7%
  vehicles     306  TP@1m  58.2%  only@2m  11.4%  missed  30.4%
  bikes       1239  TP@1m  33.1%  only@2m   1.3%  missed  65.6%
  other         69  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 659
  near persons      182: offset 33, piece 84, duplicate 0, near 30, ghost 35
  near vehicles     148: offset 43, piece 65, duplicate 0, near 40, ghost 0
  near bikes         32: offset 6, piece 7, duplicate 0, near 0, ghost 19
  near none         297: offset 0, piece 0, duplicate 0, near 5, ghost 292
===== QS r1-r3, frames testing
runs: ['bags/coda/runs/QS_v2_coda{c}', 'bags/coda/runs/QSr2_v2_coda{c}', 'bags/coda/runs/QSr3_v2_coda{c}']  windows: ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']  frames: testing

GT rows by class group (TP at the 1 m gate / found only within 2 m / missed):
  persons     3612  TP@1m  82.3%  only@2m   0.4%  missed  17.3%
  vehicles     306  TP@1m  57.2%  only@2m  12.4%  missed  30.4%
  bikes       1239  TP@1m  33.1%  only@2m   1.3%  missed  65.6%
  other         69  TP@1m   0.0%  only@2m   0.0%  missed 100.0%

unmatched predictions at 1 m: 700
  near persons      181: offset 27, piece 95, duplicate 0, near 32, ghost 27
  near vehicles     155: offset 51, piece 72, duplicate 0, near 32, ghost 0
  near bikes         24: offset 4, piece 5, duplicate 0, near 0, ghost 15
  near none         340: offset 0, piece 0, duplicate 2, near 3, ghost 335
```

## 17. R1 check (r1check.sh, 19/11 22:14)
sins c2-shape-assoc d38adae built OK. R1 = coda_vjsye2i2pcar1 (R0 + track_person_ray_offset 0 + random_seed 1 in
preprocessing and static_structures; installed cfg checked), 1 run on CODa w1 (tag R1C): e3 MOTA all 62.3 (moving 75.3),
latency 77 / 176 ms. Q0 r1-r3 on w1: 61.6 / 61.6 / 61.0 -> pass range 59.0-63.6: PASS. Chain B can start from this branch.

## 18. Chain B on R1 (20/11, 22:18 -> 06:23)

Arms on R1 (= R0 + ray_offset 0 + random_seed 1, sins c2-shape-assoc): CB0 = R1, CBW = walls off + bus size cap (r1wb),
CBN = splitter off (r1n), CBT = outdoor roof 4.5 (r1t). x3 CODa + street, lab LCB0/LCBN/LCBB x3.

CODa testing MOTA all, seq 0 / 10 / 16 (mean of 3 reps; per-rep range):
- CB0 63.5 [62.5-65.5] / 49.9 [49.8-50.2] / 56.3 [53.4-59.4]
- CBW 58.8 / 51.8 / 54.0  -> seq 0 -4.7: FAIL
- CBN 50.3 / 56.4 / 60.2  -> seq 0 -13.2 (+6.5 on 10, +3.9 on 16): FAIL
- CBT 62.4 / 51.2 / 52.3  -> seq 0 -1.1, seq 16 -4.0: FAIL
- ref Q0 (R0, chain 19/11) 60.8 / 47.5 / 54.6: R1 above R0 on all 3 seqs (different chain, same machine)
All frames: CB0 63.5/50.3/60.3, CBW 60.5/52.5/59.0, CBN 52.9/54.7/62.6, CBT 61.5/51.2/57.2.
Moving vehicles (all frames): CB0 19.2, CBW 33.9, CBN 38.4, CBT 33.9. Latency CODa med/p90: CB0 96/125, CBW 102/175, CBN 75/101, CBT 123/174 ms.

Street MOTA (15 m): R1 52.7 [52.2-53.1], wb 52.2, n 49.2 (vehicle recall 44.7 vs 50.7), t 53.0, R0 pcaq 52.5. Latency 6-7 ms med.
Lab (summary / dynamic only MOTA, a/b/c): LCB0 95.5/93.8/94.1 | 86.4/87.4/88.1; LCBN 96.2/94.0/92.9 | 87.7/86.0/86.1;
LCBB 94.8/94.1/93.1 | 89.1/87.7/89.4. No evident regression.

err_decomp (eval/diagnostics/err_decomp_chainb.txt, all frames): CBN raises vehicle TP@1m 39.1 -> 53.8% and cuts unmatched
3638 -> 3167, but persons TP 82.0 -> 79.5% and seq 0 collapses (likely: splitter off merges people in the crowded seq 0; not verified).
Ghosts with no GT near: CB0 1702, CBW 1466, CBN 1801, CBT ~similar.

Decision (pre-registered rule): no arm adopted. Reference becomes R1 (CB0). CBN is the interesting signal for vehicles
(seq 10/16 and moving vehicles) but must not apply to people: candidate for chain A (splitter off only for vehicle-class
clusters), to be named by the peer. e3ib column follows when after_chainb_ib.sh finishes.

### 18b. e3ib column (e3 + --ignore-box), 07:55

CODa testing MOTA all seq 0/10/16, e3 -> e3ib: CB0 63.5/49.9/56.3 -> 63.5/52.6/56.3; CBW 58.8/51.8/54.0 -> 58.8/54.0/54.0;
CBN 50.3/56.4/60.2 -> 50.4/58.6/60.2; CBT 62.4/51.2/52.3 -> 63.4/54.2/52.3; Q0 60.8/47.5/54.6 -> 61.5/50.4/54.6.
Dynablox -286.6/-92.2/30.1 -> -271.1/-91.6/30.1 (11: 17.0 -> 21.4, 12: -181.3 -> -169.1); M-detector -435.3/-63.3/-16.9 -> -434.9/-62.1/-16.9.
--ignore-box helps mostly seq 10 (+2-3 for all SINS arms); ranking and rule outcome unchanged (no arm adopted).
Street MOTA all (full, not the 15 m moving column of agg_e3): e3ib = e3 within 0.2 for every run.
Street MOTA all per rep: R1 43.0/42.3/41.8 (mean 42.4), R0 pcaq 42.0/44.4/44.6 (43.7), wb 44.1/45.9/44.8 (45.0),
n 38.4/39.7/38.9, t 40.8/40.7/43.6. Note: on this column R1 is 1.3 below R0 (ranges overlap); CBW is the best street arm.
Baseline files in coda_e3ib are named dynablox_*/mdetector_*; DBX_*/MDET_* symlinks added for cmp_e3.py.

## 19. User requirement: no distance window on YOLO mask points (20/11, 09:10)

The user wants no distance filtering of the points inside YOLO masks. R1 still used the mode + valley depth window capped at +-0.3 m
(yolo_leaf_depth_tolerance), so yolo_leaf_connected becomes mandatory. The user keeps yolo_leaf_nearest_cluster (with masks,
raycasting leaves no ambiguity between two masks in the same box). On 19/11, connected on R0 gave testing 51.0/46.6/55.0 vs
60.8/47.5/54.6, so seq 0 is the problem to understand.
Running r1lc_chain.sh (d708aff): RB0 (R1) vs RC0 (R1 + connected) x3 alternated on CODa + street (pcar1k vs pcar1lc) + lab
(LRB0/LRC0), then e3, e3ib, vehicles, and err_decomp incl. seq 0 only -> eval/diagnostics/err_decomp_r1lc.txt.

## 20. Disk full, cleanup, R1 vs r1lc on CODa, pooled columns, chain A started (20/11)

- ~10:30 the lab PC disk filled (another user's GLIM/SIT job in docker, ~2 GB / 30 s; not touched). r1lc_chain and the queued
  r1lc_nf_chain were stopped. Its CODa part (RB0/RC0 x3, 09:10-10:22) had finished and is valid (same bag sizes/durations as
  chain B); the street runs after 10:42 failed and were marked .done without bags.
- Cleanup with the user's OK (in this session): output bags of Q0/QC/QS x3 and CBT/CBW x3 (CODa) and street pcar1t/pcar1wb x3,
  after checking all their e3/e3 test/e3ib/e3ib test JSONs exist; the failed street pcar1k/pcar1lc markers. Kept: QB, CB0, CBN, logs.
- JSONs pushed (aad7574): coda, coda_e3[/test], coda_e3ib[/test], coda_vehicle_e3, mdp_e3, mdp_e3ib, lab_chainb for Q*, CB*, RB0/RC0.
- pooled9.py: pooled MOTA-all over the 9 windows per rep, paired gain vs reference rep range.

Pooled MOTA all (9 windows), mean [range], paired gain vs ref; e3 all | e3 testing:
- chain B, ref CB0 57.1 [56.5-58.1] | 54.8 [53.7-56.1]: CBW -0.3 | -1.0; CBN +1.3 | +2.6 (> spread 2.5 on testing only); CBT -1.5 | -1.6
- LEAFC, ref Q0 55.5 [54.8-56.4] | 52.7 [51.5-54.3]: QC -0.5 | -1.5; QB +0.2 | -0.8; QS -0.8 | -1.6
- R1 vs r1lc (same chain today), ref RB0 55.8 [54.8-57.3] | 53.4 [52.5-55.1]: RC0 +0.8 | +0.9 (e3ib +1.8 | +2.1), all <= spread
Old verdicts in the pooled form: no arm passes on both testing and all (CBN passes testing only); unchanged.
Per seq testing (e3): RB0 57.3/47.4/57.0, RC0 60.2/45.8/59.4. On R1, connected does NOT lose seq 0 (+2.9); seq 10 -1.6.
RB0 (R1, today) is below CB0 (R1, last night) on seq 0 (57.3 vs 63.5, same profile/build): between-chain variance is large.

Chain A started 11:10 (a30dd66, chainA.sh): AL0 r1lc / AB0 r1lcb / AN0 r1lcbn / AM0 r1lcbm / AK0 r1lcbk, x3 alternated CODa +
street + lab (LAL0..LAK0, lab_chaina), then e3, e3ib, vehicles, err_decomp -> eval/diagnostics/err_decomp_chainA.txt. Disk guard
kills the chain below 3 GB free. Afterwards: r1lc_nf (lcn, lcf), then the ks switches.

## 21. Chain A (20/11, 11:10 -> 22:30), all on R1 + connected

Pooled MOTA all over 9 windows, mean [range], paired gain vs AL0 (r1lc); e3 all | e3 testing (AL0 spread 4.7 | 4.9: rep r1 low):
- AL0 r1lc 56.7 [54.2-58.9] | 54.9 [52.3-57.2]
- AB0 + bus cap: -0.2 | -1.1
- AN0 + bus cap + splitter off: +2.0 | +0.8
- AM0 + bus cap + refine merge fragments: +1.8 | +1.9 (the most consistent: testing 57.0/56.9/56.4, range 0.6)
- AK0 + bus cap + shape association: +1.4 | +0.6
e3ib: AN0 +1.3 | -0.2, AM0 +1.0 | +1.1, AK0 +1.0 | +0.2, AB0 -0.5 | -1.4. No arm passes the pooled rule (gain > ref spread).
Per seq testing MOTA all (e3): AL0 59.5/50.2/57.4, AB0 62.2/49.2/55.2, AN0 48.4/54.6/58.7 (seq 0 -11 again: veto),
AM0 64.8/54.5/56.3, AK0 58.5/49.0/59.8. Moving vehicles (all): AL0 32.1, AB0 30.4, AN0 44.8, AM0 33.8, AK0 31.4.
Latency CODa med/p90: 100/152, AN0 78/103, others ~100/140-154.
Street, 15 m moving MOTA: lc 52.4, lcb 51.7, lcbn 49.7, lcbm 52.0, lcbk 50.5; full MOTA all lc 41.6, lcb 40.9, lcbn 41.9,
lcbm 41.5, lcbk 37.2 (rep 31.7). Lab MOTA a/b/c: LAL0 94.4/89.6/93.5, LAB0 91.4/95.6/94.3, LAN0 92.5/96.3/94.4,
LAM0 96.4/94.5/94.9, LAK0 94.3/92.2/92.4: no evident regression.
Reading: nothing passes; AM0 (merge fragments) is the best candidate (gain on all/testing, low spread, seq 0 and 10 up,
street and lab fine); AN0 helps vehicles and seq 10/16 but breaks seq 0 as before, also with the bus cap.
Next: r1lc_nf2 (RC1/RN0/RF0/RCC) started after A on c5-semantic-birth.

## 22. nf2: removing the depth window from the mask->box fallback (20/11 22:30 -> 21/11 00:54, CODa only)

sins c5-semantic-birth 2aff69c, all on R1 + connected. RC1 = lc (fallback with depth window), RN0 = nearest_cluster off,
RF0 = fallback off, RCC = fallback by 3D connectivity (no depth window anywhere).
Pooled MOTA all (9 windows), paired gain vs RC1; e3 all | testing (RC1 55.7 [53.4-57.1] | 53.5 [51.7-55.0], spread 3.8 | 3.3):
- RN0 +1.1 | +0.7;  RF0 +1.9 | +2.2;  RCC +2.4 (+3.9 +1.1 +2.4) | +2.4 (+2.7 -0.2 +4.6). e3ib: RCC +2.6 | +2.5, RF0 +1.8 | +2.2.
Per seq testing (e3): RC1 55.6/45.8/58.9, RN0 56.8/47.1/58.9, RF0 60.1/50.0/59.0, RCC 60.9/50.4/58.7.
Moving vehicles: RC1 42.0, RN0 46.4, RF0 41.6, RCC 45.6. Latency 100/125 ms for all.
No arm passes the pooled rule (gain <= spread), but per the 20/11 decision the base must be a no-window variant: RCC (lcc) is
the best on every column and becomes the base for the next chains.
fallback_connected counter (det.log, last periodic line; destructor "final" lines not in det.log): about 200-350 box fallbacks
per window on seq 10 / 0_w1 with ~20-40% getting a leaf, < 50 on 0_w2/0_w3/16_w1; 0.01-0.04 ms per fallback.
-> eval/diagnostics/fallback_connected_counts.txt.
DISK_ABORT at 00:54 when the street copy left 2 GB free: street (lcr/lcn/lcf/lcc) and lab not run. Partial dir
mdp_street_vjsye2i2pcar1lcr_r1 left behind (cleanup needs the user's OK).

## 23. Chain D on lcc (23/11, 12:26 -> 20:55) + videos

sins c5-semantic-birth cd01b90. DC0 = r1lcc (no depth window anywhere) / DM0 = + bus cap + merge fragments / DS0 = DM0 +
split_masked / DQ0 = DM0 + person-size confirm 3. Other users' jobs (glim, FIDO) loaded the PC during the chain: latency as
arm - DC0 only.
Pooled MOTA all (9 windows), paired gain vs DC0; e3 all | testing (DC0 57.5 [56.3-58.1] | 55.5 [54.1-56.5], spread 1.82 | 2.42):
- DM0 +1.75 (+2.6 +0.9 +1.7) | +2.50 (+3.4 +1.8 +2.4): passes on testing (> 2.42), just short on all (1.75 vs 1.82).
  e3ib: +1.7 > 1.3 | +2.5 > 2.0, passes both. Per seq testing DM0 59.6/53.4/61.1 vs DC0 54.7/52.5/58.0: all 3 up, no veto.
- DS0 -0.1 | -0.3;  DQ0 -0.4 | -0.7 (seq 0 testing 47.8 vs 54.7: veto).
Street 15 m moving MOTA: lcc 51.5 [49.6-52.6], lccbm 53.1 [51.6-54.0], lccbms 51.7, lccbmq 51.2; full MOTA all lcc 40.9,
lccbm 42.5, lccbms 42.5, lccbmq 39.7. Latency vs DC0: CODa med +0 for all (p90 +0/+2/+0), street lccbm +2 ms med.
Lab MOTA a/b/c: LDC0 95.8/93.7/87.9, LDM0 92.4/84.1/94.4 (b: pot recall 70.2), LDS0 94.7/94.4/95.4, LDQ0 95.6/93.4/93.9.
Lab: one low rep each for LDC0 and LDM0; DM0 mean 90.3 vs DC0 92.5, not a clear regression but to recheck.
ID switches per class (idsw_class.py, mean per rep, all/moving, all frames): persons DC0 73/62, DM0 85/72, DS0 80/68,
DQ0 105/87; vehicles 31/17, 34/15, 24/10, 24/16; bikes 67/1, 58/2, 67/1, 54/1. Testing: persons 35/31, 36/33, 33/30, 39/35.
DS0's 0_w1 IDSW drop was parked bikes and does not hold over 9 windows; DQ0 adds person ID switches.
err_decomp_chainD.txt: persons TP@1m DC0 81.2, DM0 82.0; vehicles 55.8 / 54.2; unmatched near vehicles "piece" 549 -> 302
with DM0 (merge fragments works on vehicle fragments).
split_masked N/M: not available (log every 50 rejoins, fewer per window); the counter is every 100 fusions from 70002e2 on.
Reading: DM0 is the chain D winner (passes testing and e3ib, just short on e3 all; street better; lab to recheck).
Videos (DM0 rep 1, EagerMOT on the right): NAS datasets_SINS/derived/videos/chainD/chainD_DM0_coda{0_w1,10_w4,16_w1}.mp4.
make_coda_video.py: CSV baselines (coda_eval.CSV_METHODS) and stereo camera (seq 16 has no front camera); bag path tested.

## 24. Lab recheck DC0 vs DM0 (23/11 22:00-22:46, same build cd01b90, x3 more: LDC1/LDM1, eval/results/lab_chaind2)

6 reps per arm, summary MOTA: LDC 95.8/93.7/87.9/96.6/90.6/93.9 (mean 93.1); LDM 92.4/84.1/94.4/94.4/92.5/92.9 (mean 91.8,
93.3 without the one failed sequence). Dynamic-only MOTA mean: DC 88.3, DM 89.2. PD recall mean: DC 87.7, DM 85.2.
Per sequence (6 reps): 1942 all 97-98.5 except LDM0b 10.1 (not reproduced in LDM1). 1947 DC 85.1 (bimodal 68.7-95.7) vs DM 91.9;
1950 DC 91.4 (4 reps ~95, 2 reps ~84) vs DM 84.2 (all 6 reps 79-86, FN ~75): a consistent DM loss on 1950, compensated on 1947.
LDM0b 1942 cause: NOT a merge. During the 34.8-54.6 s gap the person (standing still, LiDAR-only "L" detections, no YOLO
class) is detected every frame as a 0.55 x 0.23 x 1.22 m box at the right place; the tracker demoted track_30 from
potentially_dynamic to static at ~37 s and the object stopped being published, until a new track (345) at 54.6 s. A
still, unclassified person decaying to static: a one-off (not in the other 5 DM runs on 1942).
Reading: no clear lab regression for DM0 overall (mean -1.3 incl. the one-off, dynamic-only +0.9); seq 1950 is worth a look
(DM misses ~75 GT rows in every rep).

## 25. Offline analysis on the new base DM0 (user decision 23/11: r1lccbm is the base)

1) Lab seq 1950, DC vs DM, 6 reps each (eval/diagnostics/lab_fn_seq.py): person FN by cause
   (merged into a bigger box / box that exists only thanks to the bus cap / held static / not published / no detection).
   - merged 0 and bus-cap 0 in all 12 runs (1 merged row in LDC0a). Every FN has a person-size detection at the right place;
     the losses are all in the tracker (held static + not published).
   - FN by time: about 15 rows at 0-2 s (start-up) in every run, plus one event at 50-58 s worth about 55 rows. That event
     happens in 6 of 6 DM runs and in 2 of 6 DC runs (LDC0c, LDC1c).
   - Mechanism (LDM0a vs LDC0a, the run bags): at about 52.7 s the person crouches. The detected height drops from 1.7 to
     0.7-0.9 m (then back to 1.3 m), at the same position (< 0.1 m off). In the good runs the existing track (D) continues as
     PD. In the bad runs it is replaced by a new track (track_834 / track_865), which is born or quickly held static and is
     not published until about 58 s.
   - Examples (s from seq start): 52.7, 54.5, 56.5. Not a merge_fragments or bus-cap effect on the boxes; DM makes the
     re-birth on a height change systematic.
2) CODa person-loss funnel + person IDSW causes (eval/diagnostics/coda_person_funnel.py; person_funnel_chainD.txt).
   - Method: an approximation of the laptop funnel from the bags (no track_debug_csv); coasting is inferred from cluster absence.
   - Moving persons, all frames, 8637 rows, mean of 3 reps, DC0 -> DM0: lost 16.2 -> 15.4%.
     - held static by the motion rules 6.1 -> 5.3
     - no cluster (detection) 3.6 -> 3.6
     - published but given to another GT (crowd) 2.7 -> 2.8
     - eval range boundary 1.7 -> 1.6: the GT just inside 1.2 / 20 m, the prediction just outside; a metric effect, for all methods
     - coasting next to an unassociated cluster 0.8 -> 0.9; cluster with no track 0.7 -> 0.7
     - unconfirmed 0.2 -> 0.2; eval ignore zone 0.3 -> 0.3
   - Testing, moving: 16.7 -> 15.6% (held static 6.6 -> 5.2).
   - Person ID switches, per rep, all frames: re-birth DC0 53 -> DM0 50. A pre-existing track taking over the person:
     DC0 14 -> DM0 27 (doubled), plus 6 -> 6 taken over from another GT object. Testing: takeover 12 -> 15, re-birth 19 -> 17.
   Reading: merge_fragments slightly reduces "held static" (5.3 vs 6.1) and doubles the takeovers of a person by a
   pre-existing track (a merged fragment's old track inherits the person).

## 26. Chain E: static anchor (23/11 23:16 -> 24/11 04:55)

Base E0 = r1lccbm vs EB = r1lccbma (track_static_anchor_radius 0.5, sins c5-semantic-birth c15a337, v2: rejects only candidates
claimed by a moving track within 1 m). A first attempt with v1 (0736dee, tag EA) was clearly worse on 0_w1 (MOTA 48.0 vs 57.4,
FP/min 382 vs 248, counter 75k) and was stopped at the start of an EA run; EA runs kept on disk but discarded. E0 w1/r2 w1 reused.
CODa pooled MOTA all (9 windows), paired gain vs E0; e3 all | testing (E0 58.3 [56.8-60.0] | 55.8 [54.1-57.6], spread 3.3 | 3.5):
- EB +1.2 (+1.6 +1.0 +1.0) | +1.2 (+1.8 +0.8 +1.1): positive in every rep, below the spread (E0's reps vary 3.3). e3ib +1.1 | +1.0.
Per seq testing: E0 59.5/48.0/60.9, EB 60.3/51.9/60.1 (seq 16 -0.8, within E0's range: no veto). Moving vehicles 35.4 -> 42.1.
Street 15 m moving MOTA: lccbmr (E0 copy) 53.0, lccbma 52.9; full MOTA all 42.9 vs 42.4 (ranges overlap). Latency +0 / -1 ms.
Lab, 6 reps per arm (lab_chaine + lab_chaine2), pooled MOTA per rep: E0 94.4/95.6/91.9/87.2/92.1/96.0 (mean 92.9);
EA arm (= EB code) 94.7/96.2/94.0/96.1/96.3/96.1 (mean 95.6). Seq 1950: E0 87.6 (2 of 6 good) vs 91.4 (4 of 6 good);
seq 1947: E0 87.9 (one 66.2) vs 95.8 (all 95-96.5): the anchor removes the lab's bimodal losses.
Parked-then-moving risk: moving-vehicle TP per rep 122 -> 145, moving-vehicle IDSW 16 -> 15: no sign of it.
Person IDSW per rep (all frames, all/moving): E0 87/72, EB 88/68; testing 45/38 vs 39/34. Takeovers by a pre-existing track:
E0 18/35/30, EB 47/19/36 (mostly D person tracks, as in chain D): the anchor does not change the CODa crowd swaps.
Person funnel, moving: lost E0 15.4% vs EB 15.4%. Anchor counter: 2-18k candidate pairs rejected per window (not tens).
Reading: EB is consistently better (+1.2 in all 3 CODa reps, lab +2.7 and much more stable) but does not pass the pooled rule
because E0's own spread is 3.3. Decision for the user/laptop.

## 27. Crowd-swap diagnosis (24/11, offline; user adopted EB = r1lccbma as the base)

eval/diagnostics/crowd_absorb.py, crowd_absorb_chainE.txt. Per D/PD takeover A -> B (B a pre-existing D/PD track, B on the
tracker topic at the tick before), B's position in the 5 ticks before vs fused detections in the same run and in DC0
(r1lcc, no merge_fragments) at the same stamps; the person's own cluster excluded.
- 53 takeovers over E0 + EB (6 runs): B had its own separate cluster within 0.5 m in the last 2 ticks in 42 (79%).
- "absorbed" (B's position inside a neighbour's YOLO-refined F box, no own cluster): 0.
- B already on the person's cluster (no separate one) in 11; in 10 of those DC0 had a separate cluster at B's position.
- In all 10 "yes" cases B never had its own camera leaf (an F detection) in the 2 s before: a YOLO 2D-instance-id rule
  cannot separate them.
- The YOLO 2D instance id is not carried downstream: it is Detection2D.id on /yolo_seg_track/*/detections (e.g. '1'). Fused
  detections and /sins/tracker/tracks carry only id (fused_N / track_N) and results (label or state, class).
Reading: the merge_fragments absorption hypothesis does not hold for most crowd swaps; about 19% look like two persons in one
cluster that DC0 kept apart, and those have no camera instance. Crowd swaps go to after the freeze (association).
Held-static gate per track: not observable from the bags (needs track_debug_csv: a diagnostic run).

## 28. Held-static moving persons on EB: which motion gate (24/11, diagnostic run HDBG = r1lccbmadbg, 9 windows x1)

hdbg.sh (track_debug_csv per window, bags/coda/runs/HDBG_trk_<c>.csv), held_static_gates.py -> held_static_gates_EB.txt.
Moving person GT rows 8617; paired with a confirmed track within 1 m: 8491. Paired with a dynamic track: 7282.
Held (non-dynamic for >= 3 ticks): 719 rows, 8.3% of the moving rows.
- Status of the held track: static 47%, missed (coasting, not published) 41%, PD 13%.
- Out of camera FOV 75%; no class 83% (person class 17%). The persons really walk: GT speed median 1.29 m/s (p25 1.02, p75 1.55).
- Failing gates (share of held rows): point vote 50%, disocclusion 20%, consistency window 13%, size 7%, KF confidence 4%,
  speed 3%, net footprint from birth 3%.
- No gate failing: 24%. These are in the debounce: confirm_ticks 5, dyn_ticks median 2.
- Top combinations: vote alone 221, none 173, disocc 76, vote+disocc 57, cons 54, size 34 (all PD).
Reading: the point-vote evidence is the main gate holding walking, unclassified, out-of-FOV persons. Then debounce, then
disocclusion. The KF speed itself is fine.

## 29. Held-static follow-up: motion evidence and the point-to-surface veto (HDBG, held_static_veto.py -> held_static_veto_EB.txt)

The veto hypothesis (vetoed = pm_frac in [0, 0.5) on an unclassified track) does NOT hold.
Held walking persons (719 rows):
- motion_ev = 0 only 19%; vetoed 3% overall (18% of the motion_ev = 0 rows).
- pm_frac p10/50/90: 0.88 / 1.00 / 1.00; no baseline (pm_frac < 0) 31%.
- pm_n median 31, vs 94 for correctly dynamic walking persons. pm_dist about 0.6 m and pm_dt 0.6 s in both sets.
Correctly dynamic walking persons (7075 rows): motion_ev = 0 1%, pm_frac p10 0.97.
By range (held / dynamic):
- motion_ev = 0: < 10 m 27% / 1%, 10-15 m 12% / 1%, 15-20 m 14% / 1%.
- vetoed: 7%, 1%, 0% in the three ranges.
- pm_n held: 145, 25, 16.
Held rows WITH motion evidence: 579 (81%).
- Status: static 262, missed (coasting, unpublished) 250, PD 67.
- dyn_ticks below the 5-tick confirmation: 64%; dyn_ticks p10/50/90 0/3/82. Disocclusion in 23%.
- "No gate failing" rows (170): dyn_ticks p10/50/90 1/4/52.
Held episodes: 132. The dyn_ticks streak resets in 14% of them (0.16 resets per episode); at the reset ticks cons_ok 16,
vote 16, kf_conf 5, disocc 4.
Reading: most held walking persons already have motion evidence. They are lost to:
- the 5-tick confirmation not yet reached (short tracks, re-births);
- coasting tracks that are not published (missed, with dyn_ticks high in the p90 tail);
- disocclusion (about 1/4).
The veto and the point vote are minor.

## 30. Held-static: re-birth donors vs long tracks blocked by disocclusion (HDBG, held_donors.py -> held_donors_EB.txt)

Held rows with motion_ev = 1 and dyn_ticks < 5: 369.
- On tracks younger than 1 s: 24%; younger than 2 s: 37%. So most are NOT re-births.
- Young heir tracks: 31.
  - Donor within 0.6 m / 0.5 s: 3. All 3 donors never published dynamic, so inherit_motion correctly does nothing.
  - Donor within 1.5 m / 1.0 s: 8, all never published dynamic.
  - Farther: 15 (5 ever published dynamic).
  - No donor: 5.
  - Donor age at birth p50 0.60 / p90 1.65 s. Distance to the donor's KF position p50 1.00 / p90 2.17 m; to its last
    observation 1.48 / 3.51 m. Donor max dyn_ticks p50 0 / p90 13.
  - So these are chains of short tracks that were never dynamic. Widening inheritance would not help.
- Older tracks (>= 2 s, 231 rows on 18 tracks, age p50 4.9 s): status static 149, missed 74; dyn_ticks 0 in 120 rows.
  - Matched rows are mostly disocc = 1, often with large_travel = 1 (the track has already travelled far), out of FOV and
    unclassified (43 + 30 + 25 rows).
  - So these are long-lived walking tracks held static by the disocclusion block despite a large travel.
Reading: the clearest physical rule is that disocclusion must not block a track whose own net travel is already large (it
is the object moving, not a newly revealed background). Re-birth inheritance is not the lever.

## 31a. Seq 10 diagnosis on EB (24/11, offline, partial; chain F still running)
- Gap to EMMC on seq 10 (errors per rep, e3 all): +712 errors in total (15.5 points). By window:
  - 10_w1: +416 (vehicles ~285)
  - 10_w4: ~+540 (persons ~330, vehicles ~190)
  - 10_w5: +48
  - 10_w3: about 0
  - 10_w2: **-272**. SINS wins here: EMMC has 879 FP from pieces and duplicates. But SINS misses 65% of persons, mostly "held static" (39% of rows).
- Vehicles (new eval/diagnostics/coda_vehicle_funnel.py, output vehicle_funnel_seq10_EB.txt; 541 rows/rep): TP 55-60%.
  - Vehicles >= 6 m (Delivery Truck): 52-56% "unconfirmed". There is a fused cluster with about 3.5 fragments, and a non-static track, but nothing is published.
  - Side/back vehicles out of the camera FOV: 72-80% "held static" in r1/r3.
  - Offset 1-2 m: 13-18%, mostly still vehicles under 6 m. The centre sits short, towards the sensor, by -0.3 m median.
  - Vehicle FP: 226-303 per rep, made of pieces and offsets.
- Next: why the large trucks are not published (confirmation/size gate?). Persons in 10_w4: "taken by other GT" 7% (crowd).

## 31b. Seq 10 vehicles: which gate (HDBG debug CSV = EB, 10_w1/10_w4/10_w5, x1; veh_gates.py, output veh_gates_seq10_HDBG.txt)
- 541 vehicle rows, TP 55%. 242 rows not found.
- **Not a confirmation or size gate: fragmentation.**
  - Inside the GT box of a missed vehicle there are on average **6.1 debug tracks**; the funnel counted 3.5 fused detections.
  - The track nearest the GT centre is a small, **unclassified** piece of about 1.6x0.3x0.5 m:
    - static 44%, with dyn_ticks 0 and no motion evidence;
    - unconfirmed 20%, with hits 1: new fragments, re-born each scan.
  - The whole-vehicle tracks (4.1x1.4x1.8 m, class truck/car, about 2 m/s) are in 'missed' (coasting) 27% of the time, because the detection fragments do not associate to them.
  - Trucks >= 6 m: the nearest piece is a 1.6x0.2x0.3 sliver. There is no single cluster of the truck, so the bus cap is not the cause.
- Side/back out of the FOV: only 22 rows in HDBG, too few to conclude. The held-static share varies a lot by rep.
- Lever candidates, after chain F:
  1. Detection-level merge of LiDAR fragments that fall into one YOLO vehicle instance (currently merge_fragments acts on the persons' path?).
  2. Association of fragments to an existing large classified track (gate by the track's extent, not its centre).
  - To check first: does YOLO detect these trucks (camera instance present)?
- New adoption sign test: eval/scripts/analysis/sign27.py. Test on EB vs E0: 17/27 all, 18/27 testing. EB would NOT pass the new rule.

## 31c. Chain F result (24/11): FT (disocclusion travel exemption) REJECTED
| CODa | Rule | All frames | Testing frames |
|---|---|---|---|
| e3 | pooled F0 / FT (means) | 59.1 / 58.2 | 57.3 / 55.5 |
| e3 | paired gain vs ref spread | -0.9 (+2.2 -1.4 -3.5) vs 2.1 | -1.8 vs 2.2 |
| e3 | sign test (adopt at >= 19/27) | 14/27 | 13/27 |
| e3ib | sign test | 15/27 | 13/27 |

- Per sequence, MOTA-all F0 -> FT:
  - seq 0: 53.6 -> 57.8;
  - **seq 10: 55.3 -> 51.9**. 10_w4 is worse in every rep (+110/+256/+113 errors). 10_w2 persons unchanged (-21/-20/+39).
  - seq 16: 63.3 -> 62.9.
- Vehicles (moving) 33.9 -> 45.2. Person IDSW 160 -> 172.
- Street: MOTA 52.6 -> 54.1. Person recall 65.7 -> 69.9, person precision 84.9 -> 83.1.
- Lab, 6 reps per arm: roughly equal or slightly better (main MOTA 92.9-95.6 vs 91.4-96.2).
- Latency: 126/200 vs 124/197 ms.
- Decision: the base stays r1lccbma (EB). Chain G (N0/NE) uses it as the reference.

## 32. Disk cleanup + chain G launched (24/11, ~17:20)
- With the user's explicit OK in this session, old run bags were archived to the NAS, then deleted locally:
  - CODa: every tag except EB/F0/FT/HDBG, 1439 dirs, 46 GB, to datasets_SINS/derived/coda_runs_archive;
  - old street runs: 96, 23 GB, to mdp_runs_archive.
  - Checks before deleting: rsync, a checksum dry-run (no content differences), and a size check of all 3069 files.
  - Free space: 5.6 -> 79 GB.
- Chain G (chainG.sh, sins e82f9ea): N0 r1lccbma vs NE r1lccbmae (extent association), x3 CODa + street (control lccbmak), lab x6 (lab_chaing/lab_chaing2).

## 33. Chain G result (24/11 22:50): NE (extent association, r1lccbmae) REJECTED; base stays r1lccbma (N0)
- Sign test 27 pairs (errors FP+FN+IDSW): e3 all 11/27 (p 0.88), testing 9/27; e3ib 11/27 and 11/27. Rule needs >= 19/27 -> no.
- Pooled MOTA e3 all N0/NE 58.2/56.9 (gain -1.3, spread 1.0); testing 55.6/54.2 (-1.4).
- Per seq all N0 -> NE: seq 0 64.3 -> 61.7; seq 10 52.6 -> 50.2; seq 16 60.6 -> 60.5. Veto on seq 0 and 10.
- Vehicles (coda_vehicle_e2, moving): 44.8 -> 33.5 (rep 3 very low, 21.2). Funnel seq 10 (w1,w4,w5, rep 1): TP 53.8 -> 57.9%, vehicle FP 222 -> 202, held static 18% unchanged.
- Persons: IDSW all 171/163/157 vs 185/176/96 (NEr3 low but also fewer bike/vehicle TP: noisy rep). No clear crowd gain.
- Street: 52.7 -> 53.2 (vehicle recall 54.1 -> 51.5). Lab: ~equal within rep spread. Latency equal (CODa 99/100 ms median).
- Files: eval/diagnostics/*_chainG.txt; results coda N0*/NE*, lab_chaing, lab_chaing2.
- Next: smoke tests KITTI testing 0000, DOALS hauptgebaeude_1, JRDB bytes (one at a time).

## 34. Smoke tests (24/11 22:50-23:10, FINAL_RUN_SPEC 7, never scored): KITTI test_0000, DOALS hauptgebaeude_1, JRDB bytes all PASS
| run | scans in/out | nodes died | latency med/p90 (tracks) | BEV (eval/diagnostics/smoke/) |
|---|---|---|---|---|
| SMK kitti test_0000 (kitti_tracking) | 465/465 | 0 | 100/175 ms | obstacles in odom, on objects of the scan |
| SMK doals hauptgebaeude_1 (doals) | 1079/1079 | 0 | 103/104 ms | same |
| SMK jrdb bytes (JRDB_ENV=jrdb) | 1726/1726 | 0 | 25/42 ms (raw 17/33) | same (robot still) |
- DOALS conversion: 10 annotated (0 stamps not found); fitted sensor height 1.92 m (54 fits), a bit above the 1.2-1.8 m expected.
  GT flat indices land on compact person-sized blobs (median extent 0.6-0.7 m, 32-39 blobs/scan, 0% NaN): assumption OK
  (smoke_doals_gt.py, doals_h1_gt.png). Stored cloud is 1x131072 (order kept).
- KITTI: p90 175 ms (HDL-64, dense); 21 warnings 'Invalid frame ID cam2_refined' (tracker canTransform).
- JRDB: converted on the lab PC (bags/jrdb/bytes: 1726 scans, 37 people, LiDAR 1.24 m). New local venv eval/datasets/.venv
  (kiss-icp 1.3.0, python-lzf, pillow; git-excluded): odometry may differ from laptop conversions if kiss-icp versions differ.
- Fix: convert_kitti.sh / convert_doals.sh fall back to ~/.venvs/sins_eval when eval/datasets/.venv is missing.
- Note: bags/replay/run_method.sh has DUR +3 s, the repo version +15 s (all lab runs so far used +3).
- New tools: eval/diagnostics/smoke_bev.py, smoke_doals_gt.py.

## 35. Chain H launched (25/11 10:45): H0 r1lccbma vs HV r1lccbmav (vehicle-anchored fragment merge), user "parti"
- Why (veh_leaf_cover.py on N0 seq 10 w1/w4/w5, 250 missed vehicle rows): in the camera FOV 52% hold a YOLO vehicle-classed
  piece next to unclassified pieces; the classed piece covers ~46% of the vehicle length (30% for >= 6 m). Side/back: 78%
  only unclassified pieces (no camera, not addressed). yolo_refine_merge_fragments (already in the base) only absorbs pieces
  inside the leaf box, which is itself partial.
- sins 7cb2245: fragment_merge_vehicle_anchor (default off) in mergeAtObjectScale: unclassified piece + car/truck/bus piece only,
  gap <= fragment_merge_max_gap (0.8), height overlap >= 50%, union width <= fragment_merge_vehicle_max_width (2.8), size filter.
  Counter/cost: object-scale merge line (10_w1: 1.4-1.8 merges/scan, 0.65-1.1 ms/scan).
- Smoke 10_w1 (HSM, 1 rep): errors 512 vs N0 r1-r3 567/533/524; vehicle funnel TP 50.0 -> 70.9%, vehicle FP 174 -> 100,
  >= 6 m TP 33.9 -> 39.4%. Latency p90 175 vs 125 ms (machine load 4-7 from another user's jobs; check in the chain).
- Chain: CODa x3 9 windows, street lccbmah (control copy) vs lccbmav, lab LJ0/LJV + LJ1/LJV1 (lab_chainh, lab_chainh2).
  Risk to check: a pedestrian within 0.8 m of a classed vehicle absorbed into it (takeover/person funnel chainH).

## 35a. Peer answers (25/11) and rule hold on chain H
- DOALS sensor height 1.92 m accepted (per-sequence fit, goes in the manifest). kiss-icp 1.3.0 for the final JRDB conversion
  (laptop matches): pinned in eval/datasets/jrdb/requirements_convert.txt.
- run_method DUR: ALL development runs so far (lab PC) used bags/replay/run_method.sh with +3 s. Align bags/replay to the repo's
  +15 s ONLY at the freeze (05/12), for all final runs; not during chain H (A/B arms must stay identical).
- "Invalid frame ID <cam>_refined" (tracker canTransform, enable_calibration false) is not KITTI-only: JRDB bytes 46 (cam0_refined),
  CODa N0 10_w1 16 and 0_w1 24 (front_camera_refined, 1 stereo_camera_refined), DOALS 0 (no camera). Peer 25/11: harmless, tf2
  prints it per canTransform on an unknown frame; tracker falls back to the optical frame (logged once). No fix before the freeze.
- Chain H: HV anchors on the car/truck/bus class with a constant width cap (2.8 m). Peer flags the standing rule "no per-cluster-type
  thresholds; class-agnostic fixes". Chain runs; HV is NOT adopted even if it passes until the user accepts a class-anchored rule or a
  class-agnostic form is found (candidate: any dynamic-class YOLO piece anchors, width limit from that piece's own 2D box/mask extent).
- User (via peer, 25/11): HV2 NOT written yet. If chain H shows a real pooled gain for HV (sign test near/above 19/27, no vetoes),
  write HV2 (class-agnostic: any track_semantic_dynamic_classes piece anchors; candidate >= 80% of points inside the anchor's YOLO
  2D box + 5% margin; generic gap fragment_merge_max_gap and 50% height overlap; no width cap; detector subscribes to the per-camera
  Detection2DArray + camera_info only when on) and launch chain H2 by 01/12. Otherwise HV2 is dropped. HV is not adoptable either way.

## 36. Chain H result (25/11 16:29): HV (class-anchored vehicle fragment merge) — no real gain; not adoptable anyway
| | H0 | HV |
|---|---|---|
| sign test e3 all / testing | — | 17/27 (p 0.12) / 15/27 (p 0.35) |
| sign test e3ib all / testing | — | 17/27 / 17/27 |
| pooled MOTA all (spread) | 57.1 [55.5-58.2] | 57.7, gain +0.6 (-1.7 +0.2 +3.2) <= spread |
| pooled MOTA testing | 54.6 | 55.1, gain +0.5 (-0.8 -0.6 +2.8) <= spread |
| per seq all 0 / 10 / 16 | 56.2 / 52.5 / 60.8 | 59.0 / 53.9 / 60.1 |
| per seq testing 0 / 10 / 16 | 53.4 / 52.5 / 56.6 | 60.1 / 53.2 / 55.1 |
| vehicles moving (coda_vehicle_e2) | 38.0 [35.8-41.3] | 44.7 [33.4-51.2] |
| seq-10 vehicle funnel (w1/w4/w5, r1-r3) TP / vehicle FP | 49.5% / 246 | 56.7% / 163 |
| >= 6 m vehicles TP | 38.5% | 33.9% |
| person IDSW all (r1/r2/r3) | 71/147/125 = 343 | 134/153/162 = 449 |
| person IDSW testing | 39/52/49 = 140 | 54/48/55 = 157 |
| takeover events (r1/r2/r3) | 18/101/77 = 196 | 78/120/94 = 292 |
| street MOTA / vehicle recall | 52.6 / 52.9 | 52.4 / 48.5 |
| lab (12 runs/arm) | MOTA 92.5-95.8 | 93.0-96.3, within noise |
| latency CODa med/p90 | 100/173 | 100/175 |
- Reading: vehicles improve (TP +7 points, vehicle FP -34%, offset 13.5 -> 6.3%), but the sign test stays below 19 (17/27, 15/27),
  pooled gain within the rep spread, seq 16 testing -1.5, street vehicle recall -4.4. Persons: IDSW +31% (all) and takeovers +49%:
  the risk of merging a pedestrian into a nearby vehicle/piece shows up. H0 r1 is unusually low (71 IDSW, 18 takeovers).
- veh_leaf_cover: missed vehicles with "classed + others" 42% -> 20% (the merge does what it is meant to); what remains is
  mostly unclassified-only (no YOLO piece) 55% -> 71% of a smaller set.
- Lab ground-model check (labgrid.sh, LGP0/LGG x6) launched 16:35 right after.
- Decision (peer, by the rule the user agreed, 25/11): HV2 DROPPED. HV (fragment_merge_vehicle_anchor) stays in the code, default off,
  not adopted. Freeze base: r1lccbma; the lab ground model is decided by the LGP0/LGG check. Nothing else is launched until the
  user decides whether to freeze earlier (no candidate left for a last chain).
- Peer 25/11: container ultralytics 8.4.202 (torch 2.15.0+cu132, CUDA 13.2), now a manifest field. sins c5-semantic-birth 4d7d5c3
  (ablation-only switches, default off) not pulled yet: pulled after the lab ground check. Street dropped from the reported
  datasets (user): not in run_final.sh; CROSSLAB mocap experiment replaces it, nothing converted before the freeze.

## 37. Lab ground model check (25/11 16:35-18:20): planes (LGP) vs grid (LGG), 6 reps each alternated -> PLANES stays (declared)
| mean of 6 reps [range] | planes (lab_ucar1lccbma) | grid (lab_ucar1lccbmag) |
|---|---|---|
| MOTA (summary) | 94.6 [91.6-96.7] | 95.5 [94.0-96.9] |
| MOTA dynamic-only | 88.3 [86.2-90.2] | 87.0 [85.7-88.8] |
| recall dynamic | 94.1 [92.2-95.2] | 91.9 [91.0-93.0] |
| latency med / p90 | 91 / 114 ms | 90 / 113 ms |
- Grid loses ~2.2 points of dynamic recall in every rep (its best rep 93.0 is below the planes mean; 4/6 grid reps below the worst
  planes rep) and 1.3 of dynamic-only MOTA; it gains ~1 point of full MOTA (fewer FP). The dynamic-recall drop is consistent, not
  rep noise -> "clear regression" on the lab's primary quantity: the frozen lab profile keeps ground_model planes, declared as a
  per-environment option (indoor flat floor), both numbers reported. Files: eval/diagnostics/lab_ground.txt, results lab_ground(2).

## 38. Freeze prep 25/11 evening (freeze 27/11 morning, user)
- Pulled: repo has aa382d84 (coda_eval) and the peer's HOTA commit; sins c5-semantic-birth 4d7d5c3 (ablation switches, default off).
- Peer agreed: lab keeps ground_model planes ("planes for flat indoor floors"), both numbers reported; final lab profile lab_ucar1lccbma.
- JRDB 15 Hz counts: the 19 keys recomputed from the frozen CODa tracker.yaml = 1.5 x value with Python round (half-to-even:
  10.5 -> 10, 31.5 -> 32), 0 mismatches with jrdb/overrides.yaml: no change.
- eval/results/final/PROFILES.md DRAFT: md5 of the 5 final cfg folders (coda method, kitti_tracking, doals, jrdb, lab);
  md5 stable across make_cfg regeneration. Recomputed at the tag on 27/11.
- CODa new 2/3/18 on the NAS: 3d_comp / 2d_rect cam0+cam1 complete per seq (2: 1720 frames, 985 bbox; 3: 900/500; 18: 1000/400),
  what coda_to_bag.py + coda_stereo_bag.py read. md5sum -c over MD5SUMS_new_sequences_2_3_18.txt: 12796 files OK, 0 failed.
- Disk 58 GB free.

## 39. 26/11: videos of the current base; CODa 2/3/18 converted (user OK)
- Videos (peer request): NAS derived/videos/current/ (12 files + MD5SUMS.txt), H0 rep 1 (r1lccbma) vs EMMC on CODa 0_w1, 10_w2, 10_w4,
  16_w1; SINS-only KITTI test 0000 and JRDB bytes (smoke runs). Web versions two-pass <= 13.5 MB. Late (06:05): my web-encode wait
  loop pgrep-matched its own command line overnight.
- CODa 2/3/18 (user "Sì, converti oggi" in this session, overriding "not before the freeze" for the conversion only): 9 windows
  fixed in FINAL_RUN_SPEC 2 from the span limits (901b5e07), converted with convert_coda_heldout.sh (--no-camera) into
  bags/final_scratch, copied to NAS derived/coda_windows/ (45 entries, checksum verified), scratch deleted. Frames per window as
  expected; GT row counts only: 2_w1 400 (2 instances), 2_w2 3948, 2_w3 3937, 2_w4 3368, 3_w1 7857, 3_w2 2842, 18_w1 1384,
  18_w2 1202, 18_w3 3410. No SINS run, no scoring until after the paper-v1 tag.

## 40. 26/11 local rescoring of the current base (NAS offline; peer request): HOTA/IDF1 and the state/PD views
- Same profile r1lccbma, three chains x3 reps (EB chain E, N0 chain G, H0 chain H), 9 tuning windows, latest coda_eval (HOTA),
  testing frames via the local CODa metadata (eval/datasets/coda_metadata). 810 JSONs in eval/results/coda_dev_views/<view>[/test]/.
  Lab: run_own_eval on 18 reps (LN chain G, LJ chain H, LGP ground check), local mocap, dyn 0.3/0.2/0.4 -> eval/results/lab_dev_views/.
  Tables: eval/diagnostics/dev_views_{coda,lab}.txt (eval/scripts/analysis/dev_views.py).
| CODa e3 (mean of 3 reps) | MOTA all / test | IDF1 all / test | HOTA all / test | recall D / PD (all) |
|---|---|---|---|---|
| EB | 59.5 / 57.0 | 67.5 / 68.3 | 56.1 / 57.8 | 80.4 / 34.8 |
| N0 | 58.2 / 55.6 | 66.7 / 68.0 | 55.5 / 57.2 | 80.7 / 36.1 |
| H0 | 57.1 / 54.6 | 65.9 / 67.0 | 55.3 / 56.8 | 80.2 / 32.0 |
- Views (all frames, EB/N0/H0 MOTA): state buffer 0.5 s 60.7/59.2/58.2 (~+1); pd-prev-observable 47.8/46.6/46.0 (~-12, PD recall
  ~24 vs ~35); dyn 0.2 ~-0.5, dyn 0.4 ~+0.2 (recall D 78 / 81). HOTA moves little across views except pdprev (~49).
- Lab (6 reps per group, dyn 0.3): MOTA 94.6 / 94.3 / 94.5, IDF1 90.7 / 83.1 / 95.0, HOTA 82.2 / 77.0 / 84.8 (LN / LJ / LGP), ranges
  IDF1 72-98: identity metrics on the lab are dominated by rep noise.
- WARNING, drift of the SAME profile across chains: CODa MOTA all 59.5 (E, 23/11) -> 58.2 (G) -> 57.1 (H); ranges barely overlap
  (EB 58.4-61.1, H0 55.5-58.2), HOTA 56.1 -> 55.3. sins changed only by default-off options between chains (c15a337 -> e82f9ea ->
  7cb2245); machine load differed (other user's jobs, load 4-7 during H). To check before the final runs: rep spread and load
  for the final x5 CODa tuning, and possibly one EB-vs-H0 build comparison.

## 41. Same-profile drift check (26/11, peer): QD under load inconclusive; QE queued for a quiet machine
- QD/QDr2/QDr3 = sins 4d7d5c3, r1lccbma, w1/10_w4/16_w1 (largest H0-EB gaps). The wait gate (load1 < 3) passed at 2.92 and the
  GLIM job came back: load1 during the runs median 5.5, max 8.9 (eval/diagnostics/drift_qd_load.txt); latency p90 on w1 329-400 ms.
| errors e3 all, mean of 3 (reps) | EB | N0 | H0 | QD |
|---|---|---|---|---|
| w1 | 447 | 426 | 525 | 519 (498 500 558) |
| 10_w4 | 648 | 683 | 704 | 668 (627 734 644) |
| 16_w1 | 2316 | 2474 | 2466 | 2382 (2473 2248 2424) |
- Reading: under load QD reproduces H0 on w1 and sits between EB and H0 elsewhere; latency is clearly degraded by load. Consistent with
  load, not proof. QE (same setup) waits for load1 AND load5 < 1.5 (until 06:00 27/11), load logged -> eval/diagnostics/drift_qe_load.txt.
- Code audit by the peer (c15a337..4d7d5c3, defaults): no behaviour change.
- QE (26/11 13:08-13:25, gate passed at load 0.10/1.47; load1 during runs median 2.9 = mostly SINS itself, max 5.4):
| errors e3 all, mean of 3 | EB | N0 | H0 | QD (loaded) | QE (quiet) |
|---|---|---|---|---|---|
| w1 | 447 | 426 | 525 | 519 | 431 (384 411 498) |
| 10_w4 | 648 | 683 | 704 | 668 | 721 (673 785 705) |
| 16_w1 | 2316 | 2474 | 2466 | 2382 | 2367 (2378 2380 2344) |
  Testing frames w1: EB 62, H0 78, QD 79, QE 59. Reading: on w1 (crowd, heaviest per scan) the quiet rerun returns to EB: the
  H0/QD loss there was load. 10_w4 and 16_w1 differences are within the per-window rep spread (10_w4 QE reps span 112 errors).
  No sign of a code change; the "drift" = load on w1 + rep noise. QE latency p90 on w1 still 226-276 ms (SINS self-load on w1).
- Gate note: SINS alone pushes load1 to ~2.5-3, so "load5 < 1.5" makes each run wait several minutes after the previous one. The
  GLIM job runs from a tmux session under the same uid (another person's, not touched). Proposal: gate on CPU used outside the
  jo_sim_sins container (cgroup) instead of the global load.
- 26/11 afternoon: coda2_w1_stereo and coda2_w2_stereo were missing on the NAS after the maintenance (existed at 10:57). Regenerated
  with coda_stereo_bag.py (same settings; same sizes 1.9/2.4 GB), copied and verified. Full check: all 9 windows re-converted locally
  (deterministic converter) and compared file by file with the NAS: 72/72 md5 OK. Reference list now on the NAS:
  derived/coda_windows/MD5SUMS_coda_2_3_18.txt. Videos MD5SUMS also OK. Scratch copies deleted after verify.

## 42. Freeze handoff (26/11 17:10): coordinator offline from 17:15; freeze 27/11 to be done by this session
- A scheduled 07:30 autonomous freeze (tags, sins merge into main, push, start of the final runs) was DENIED by this session's
  permission system: it needs the user present in this session. The freeze starts when the user next activates the session.
- run_final.sh made ready: CODa profile coda_vjsye2i2pcar1lccbma, CODa inputs from derived/coda_windows; stage keeps real local
  files (CODa tuning _gt.csv/_odom) and unstage removes only symlinks (it would have deleted them).
- OPEN: KITTI training, DOALS and JRDB held-out inputs are not converted yet (derived/final_inputs does not exist); the user approved
  early conversion only for CODa 2/3/18, so these are converted after the tag (KITTI ~21 seqs, DOALS 8, JRDB 6).

## 43. FREEZE (26/11 evening, user in this session: "Procedi stasera con tutto")
- Final inputs: KITTI training 0000-0020, DOALS 8, JRDB held-out 6 (+ pano ignore) converting since 17:04 into
  NAS derived/final_inputs/<ds>/ (one item at a time via bags/final_scratch, rsync checksum verify, MD5SUMS.txt per dataset).
- Profiles regenerated, md5s identical to the 25/11 draft; the 5 generated cfg folders committed in sins.
- sins: tag paper-v1 = 9ea5942 on c5-semantic-birth (includes the ablation switches, default off); main fast-forwarded to it; pushed.
- jo_sim: tag paper-v1 at the commit with the final PROFILES.md (this one). From here: no code/parameter change without a dated erratum.
- Build from the tag OK (sins paper-v1 9ea5942; the 5 final cfgs installed). bags/replay/run_method.sh patched to DUR +15 (dev copy with
  +3 kept in bags/final_scratch/logs/run_method.sh.dev_DUR3); run_coda/kitti/doals/jrdb.sh copied from the repo (note: the previous
  bags/replay/run_coda.sh was overwritten without a diff; the dry run below on w3 behaves as the dev runs).
- Inputs: KITTI 21 + DOALS 8 on NAS final_inputs with MD5SUMS (17:04-18:20). JRDB: jrdb_pano_ignore needs the converted bag/odom/gt in
  bags/jrdb (links added in the conversion script), running.
- Dry run (DRY=0, tag SMK2, outputs in bags/final_scratch/dryrun, gate 60 s so flagged "loaded"): CODa w3 end to end incl. gate,
  manifest (sins 9ea5942, md5 7d3af8d3, 0 dropped, latency 123/151), all 6 CODa views + persistence, NAS-style copy, requeue + rerun.
  w3 errors 27 vs dev H0 28-31 / EB 24. Lab 1952 dry run running.
- Harness changes after the jo_sim tag (no method/parameter change): run_final NO/RES overridable for the dry run.
- Final chain started (eval/scripts/final/final_chain.sh, log bags/final_scratch/logs/final_chain.log): waits for the JRDB
  conversion and the dry run, then coda_new x3, KITTI x3, DOALS x3, CODa tuning x5, 11/12 x3, JRDB x3, lab x6. Ablation (spec 6) not
  yet queued.
- 20:37 final inputs complete: KITTI 21, DOALS 8, JRDB 6 (+pano) on NAS final_inputs/<ds>/ with MD5SUMS.txt. Dry run lab 1952 end to end
  (mocap scoring over the selected run; requeue + select_run with both flagged -> orig kept, loaded). Final chain started ~20:40 (SF 2_w1).
- Baselines PC ("Generazione 2D box e conversione KITTI"): eval code at jo_sim paper-v1 exported to NAS
  derived/final_inputs/jo_sim_paper_v1/jo_sim_paper_v1_eval.tar.gz (git archive of the tag, md5 alongside) with the exact e3/state
  command lines; told the CODa 2/3/18 GT is final and may be opened (after the freeze). SINS output paths and 2D detection topics sent.

## 44. CODa 2/3/18 final runs done (26/11 22:08)
- 9 windows x3 (tags SF, SFr2, SFr3), profile coda_vjsye2i2pcar1lccbma (paper-v1). All 27 runs: gate quiet, no flags,
  0% dropped on all three topics, latency p90 77-176 ms (2_w2 highest, as in the dry run). Requeue empty, no reruns.
- Scores in eval/results/final/coda_new/{e3,e3ib,state,pdprev,dyn0.2,dyn0.4}[/test] and persistence/ (not read here:
  no analysis while timed runs continue). Bags + manifests on NAS derived/sins_final/coda_new/<w>_r<k>/.
- Baselines PC told the files exist (2D detections in the SINS replay bags). KITTI 0000-0020 x3 started 22:08.
- Ablation (FINAL_RUN_SPEC 6): 9 coda_abl_* overrides written and cfgs generated, NOT installed or queued; the automatic
  ablation chain was blocked by the permission system, waiting for the user's decision.

## 45. KITTI final runs done (27/11 03:45): two problems, user decision needed
- 21 seqs x3 + reruns, profile kitti_tracking (paper-v1), gate quiet on every run (no foreign load).
- (1) SINS cannot keep up on the lab PC with the KITTI training sequences: 16/21 seqs drop 3-94% of the scans
  (0018: 94%, p90 ~6 s; 0009: 54%; 0008: 39%; 0001/0004/0007/0019/0020: 19-32%), p90 500-1700 ms vs the 175 ms
  "quiet" value, which came from the test_0000 smoke run only (sparse). Origs and reruns agree (+-3%): it is not load, it
  is scene density. select_run marks these "loaded" (both flagged) although the gate was quiet: wording only.
  Clean: 0006, 0011, 0012, 0016, 0017 (0 dropped); 0000/0002/0015 only p90 flag.
- (2) Scoring bug (scorer only, SINS outputs are fine): coda_eval.build_gt reads the GT with keep_default_na=False, so in
  sequences that have empty-frame rows (track_id -1, all fields empty) the npts column stays text and
  `astype(int)` fails on '908.0000'. coda_eval views missing for 0001, 0002, 0006, 0007, 0009, 0013, 0018 (all reps).
  Fix proposal (erratum, after the chain, no edits during timed runs): `obj['npts'].astype(float).astype(int)`;
  rescore those 7 seqs from the NAS bags. TrackEval files (sins_to_kitti) exist for all 21 seqs.
- TrackEval data handed to the baselines PC: eval/results/final/kitti/trackeval/<TAG>/data, tags SF/SFr2/SFr3 (21 seqs)
  and SF_rerun/SFr2_rerun/SFr3_rerun (16 rerun seqs); which counts per seq: NAS sins_final/kitti/<seq>_r<k>/selected.json.

## 46. User decisions on lab_queue 45 (27/11, user in this session: "ok")
- KITTI: redo the 21 seqs x3 on the user's laptop from the same tag (sins paper-v1 9ea5942, jo_sim 29aac706, profile
  kitti_tracking md5 38073224...), same run_final.sh flow and gate, inputs NAS final_inputs/kitti (MD5SUMS.txt). Tags
  SFL/SFLr2/SFLr3 (L = laptop); lab-PC KITTI runs kept on NAS, reported only as the lab-PC drop-scan note. Needs the
  laptop session (offline since 26/11 17:15) or the user at the laptop.
- ERRATUM E1 (dated 27/11, scorer only, no SINS code/parameter): eval/coda_eval.py build_gt casts npts with
  `astype(float).astype(int)` (text column when the GT has empty-frame rows). Applied after the final chain ends (no edits
  during timed runs); then the 7 KITTI seqs without coda_eval views are rescored from the NAS bags. No effect on any
  file that scored before (same values for numeric columns): check by rescoring one CODa and one KITTI json and diffing.
- 27/11 update: the laptop has no NAS access (it is at the user's home). Plan: this afternoon the user attaches a USB disk to
  the lab PC; copy final_inputs/kitti (21 GB) + MD5SUMS, verify; on the laptop link /mnt/nas-imperatore/datasets_SINS to
  the disk (run_final.sh unchanged); outputs (~2-3 GB) come back on the disk, copied to NAS sins_final/kitti_laptop + verify.

## 47. Final chain done (27/11 13:22) + erratum E1 + timing diagnosis (read-only)
- Chain: FINAL ALL DONE 13:22. JRDB x3 and lab x6 committed (e55431ee). Lab: 0-0.17% dropped, no reruns.
- ERRATUM E1 applied (coda_eval.py build_gt, npts cast via float). Check: SF_0005 (KITTI) and SF_2_w1 (CODa) rescored with
  E1 give metrics identical to the committed files. The 7 KITTI seqs (0001 0002 0006 0007 0009 0013 0018) rescored from NAS.
- Timing diagnosis (user requirement via laptop: every scan <= 100 ms, no drops), r1 runs on the lab PC, per scan from the
  bags (eval/diagnostics/timing_perscan.py, in container) + per-node windows from det.log (timing_summary.py), outputs in
  eval/results/final/timing_diag/summary.txt. Latency = rec - stamp, median / slowest 10%:
  | run | det lat | track lat | dets/scan | tracks (tracker) | preproc ms | dbscan lidar ms | fusion wait ms | tracker tick ms |
  | KITTI 0018 | 150 / 200 | 2475 / 5838 | 371 | ~? (no tick line) | 97 | 58 | 38 | stalls: 18 tick outputs for 339 scans |
  | KITTI 0006 | 75 / 100 | 100 / 150 | 205 | 339 | 47 | 22 | 9 | 27 (assoc 20, max 39) |
  | CODa 2_w2 | 98 / 198 | 121 / 200 | 111 | 246 | 26 | 31 (max 66) | 40 (max 71) | 20 |
  | CODa 3_w1 | 75 / 100 | 97 / 125 | 100 | 206 | 31 | 16 | 39 | 9 |
  | lab 1945 | 89 / 114 | 91 / 116 | 44 | 69 | 3 | 9 | 39 | 2 |
  Findings:
  1. KITTI 0018: the detector keeps up (all 339 scans out, 150 ms); the TRACKER collapses (95% of scans never get tracks,
     2.5-5.8 s). It never reaches 50 ticks, so its tick-timing line is never printed: stage unknown. 0006 with 205 dets and
     339 tracks costs 27 ms, so cost grows much faster than linear between ~200 and ~370 detections per scan
     (association/fallback/occlusion-ray parts are the candidates). Laptop diagnosis: print tick timing every tick on 0018.
  2. Many dets per scan on KITTI: 45 m crop -> 250-420 LiDAR clusters (CODa 25 m: 115-140). Crop also doubles preprocessing
     (0018 97 ms vs CODa 26-31 ms; raw 116k pts, voxel budget 30k reached).
  3. CODa/lab (no drops, p90 > 100 ms): the floor is the fusion wait for the camera leaves, ~39-40 ms in every run (max 71
     on 2_w2), plus preproc + dbscan; tracker is small (2-20 ms). Lab: preproc 3 + dbscan 9 + wait 39 = ~51 ms of an 89 ms
     detection latency: ~40 ms is outside the logged stages (YOLO/leaf path, queues, recorder) - YOLO ms is not logged.
  Lab-PC absolute values; the laptop is ~2x faster on CODa, so judge 100 ms there.

## 48. Chain RQ started (27/11 17:14, user in this session: "Confermo"; post paper-v1, the tag is untouched)
- Build: sins c6-reacquire-tick 6b3563c = c6-reacquire 4e99d91 (track_reacquire_*, default off) + tick_report_every
  (default 50 = unchanged). Cfgs: coda_vjsye2i2pcar1lccbmarq (RQ = final + reacquire 1.0/1.5/2.5) and kitti_tracking_tick.
- eval/scripts/final/chain_rq.sh (same run_final harness: gate, manifest, requeue): (1) KITTI 0018 with tick timing every
  tick (tag DBGT); (2) MF vs RQ on CODa dev (0 w1-3, 10 w1-5, 16_w1), reps alternated MF1 RQ1 RQ2 MF2 MF3 RQ3; NAS
  sins_final/dev/{kitti_tick,rq/<arm>}, scores eval/results/dev/; then the chain rebuilds paper-v1.
- 17:20 KITTI 0018 tick debug (DBGT, tick timing every tick; 19 ticks processed out of 339 scans): the ASSOCIATION stage is
  the stall and the live track count runs away. Per tick (ms): assoc 78 / 28 / 55 / 121 / 201 / 336 / 448 / 730 / 814 /
  1339 / 1431 / 1914 / 2172 / 2599 / 4119 / 3900 / 4590 / 4297 / 4608 with tracks 360 -> 455 -> 582 -> 682 -> 785 -> 860 ->
  947 -> 1012 -> 1158 -> 1207 -> 1286 -> 1345 -> 1430 -> 1604 -> 1629 -> 1711 -> 1688 -> 1698 -> 1622; every other stage
  stays small (prep 1-2, fallback 0-8, matched 0-15, spawn 2-67, publish < 1.5). Assoc grows faster than quadratic in the
  track count (455 -> 1700 tracks: x3.7 tracks, x160 time), consistent with a dense O(n^3) assignment.
  Loop: ~370 detections/scan, of which ~100 per tick are left unmatched and spawn tentative tracks; tracks die by missed
  TICKS (max_missed 7, 21 classified), so the population settles at hundreds-to-thousands of tracks; a slow tick skips scans,
  which makes predictions stale, fewer matches, more spawns. 0006 for comparison: 205 dets, 339 tracks, assoc 20 ms.

## 49. Chain C7 queued (27/11, user in this session: "Si"): per-component assignment (sins c7-assign-components 220a266)
- eval/scripts/final/chain_c7.sh waits for chain RQ to end (untouched), builds 220a266 (track_assignment_components,
  default off = paper-v1), then: (1) KITTI 0018 tick timing flag on (ACT); (2) identity flag off vs on: KITTI 0006 and CODa
  w1 (IDOFF/IDON); (3) flag on (AC) on the 7 seqs with the most lab-PC drops: 0018 0009 0008 0004 0007 0019 0020; then
  reinstalls paper-v1. Profiles (dev only): kitti_tracking_tick_ac, kitti_tracking_ac, coda_vjsye2i2pcar1lccbmaac.
  NAS sins_final/dev/c7/, scores eval/results/dev/c7/.

## 50. Official paper-v1 latency = the final runs (lab PC, quiet-gated; agreed with the laptop 27/11), from the manifests
(selected run per item/rep; latency = rec - stamp of /sins/tracker/tracks, lat_tracks.py; values come in ~25 ms steps)
| dataset | runs | median ms | p90 ms (median, range) | runs p90 > 100 | drops |
| CODa 2/3/18 | 27 | 100 (50-125) | 124 (77-176) | 22/27 | 0 |
| CODa tuning + 11/12 | 63 | 103 (51-149) | 171 (101-375) | 63/63 | max 2.0% |
| KITTI | 63 | 275 (75-2700) | 1250 (100-6075) | 60/63 | median 10.4%, max 94.4%, 39 runs > 2% |
| DOALS | 24 | 102 (100-149) | 125 (103-151) | 24/24 | 0 |
| JRDB | 18 | 25 (17-42) | 33 (25-50) | 0/18 | max 0.1% |
| lab | 36 | 90 (85-99) | 112 (104-121) | 36/36 | max 0.2% |
Against the user's requirement (every scan <= 100 ms, no drops) only JRDB passes on the lab PC.

## 51. Chain NW queued (27/11, user in this session: "confermo", rigorous route)
- eval/scripts/final/chain_nw.sh waits for chains RQ and C7, checks sins = paper-v1, generates coda_vjsye2i2pcar1lccbmanw
  and lab_ucar1lccbmanw (final + fusion_timeout_sec 0.05 -> 0.0, cfg diff logged in logs/nw_cfg_diff.txt), installs them
  (paper-v1 binary), then MF vs NW alternated: CODa dev x3 (MF1 NW1 NW2 MF2 MF3 NW3), lab 6 seqs x3 (same order).
  NAS sins_final/dev/nw/{coda,lab}/<arm>, scores eval/results/dev/nw/. YOLO path timing from the recorded 2D detection
  topics (image stamp -> publish), no harness change. Baseline image (CenterPoint + ST/EMMC/DFM): not queued, no user OK yet.

## 52. Chain RQ result (27/11, 17:20-21:50): reacquire radius 1.0 / speed 1.5 / max 2.5 vs the final profile, CODa dev x3

Both arms on sins 6b3563c (c6-reacquire-tick), MF = coda_vjsye2i2pcar1lccbma, RQ = coda_vjsye2i2pcar1lccbmarq. Reruns
picked by selected.json (MF 5, RQ 7). Script eval/scripts/analysis/rq_cmp.py; persistence pooled in
eval/results/dev/rq/persistence_pool_gap0_{MF,RQ}.json.

- Sign test (errors FP+FN+IDSW, rep k vs rep k): e3 all 3/27, e3 testing 4/27, e3ib 4/27 | 4/27, pdprev 6/27 | 5/27.
  RQ is NOT adopted.
- Pooled MOTA MF -> RQ: e3 all 58.7 -> 50.1 (-8.6), testing 56.3 -> 46.8 (-9.5), pdprev 47.9 -> 43.2.
  Vetoes on seq 0 (62.8 -> 48.1) and seq 10 (51.8 -> 38.3) in all and testing. Worst windows: w1, 10_w3, 10_w4, 16_w1.
- [reacquire] counter: RQ median 46 per run (1416 total), MF 0 (radius 0 = off).
- Persistence gap 0 (pooled KM, MF -> RQ): still any S(1 s) 0.36 -> 0.34, moving any 0.78 -> 0.86;
  identity same rate at exit 0.917 -> 0.874, at stop 0.85 -> 0.77. More persistence for moving agents, but identity is worse
  and errors grow much more.
- Latency median 102 | 102 ms, p90 median 165 | 153, p90 > 100 on 27/27 for both arms; drops max 2.0 | 1.8%.
  Foreign CPU max 66 | 63%.
- Not done yet: persistence --gap 0.5 and exit_loss_causes gap 0.5 need the bags from the NAS (CPU cost). Deferred until
  chains C7 and NW are finished, so they do not overlap the timed runs.

## 53. Chain C7 result (27/11, 21:51-22:51): Hungarian per connected component (sins 220a266, track_assignment_components)

- KITTI 0018 tick (tick_report_every 1). paper-v1 run DBGT (19 tick reports) vs ACT run (components on, 339 tick reports):
  - assoc median 1339 -> 17 ms, max 4608 -> 32 ms; spawn median 25 -> 7 ms;
  - live tracks median 1207 -> 904, max 1711 -> 1136;
  - dropped tracker outputs 94.4% -> 0%; latency median 2475 -> 200 ms, p90 5525 -> 225 ms.
  - Detections reach the tracker callback already 150-200 ms old, so 0018 stays above 100 ms (cause upstream, not assoc).
- Identity off vs on (same binary 220a266): CANNOT be shown from live runs.
  - The tracker input already differs between two runs: KITTI 0006 fused/detections3d is byte-identical on 1/270 msgs,
    odometry 269/269. Replay non-determinism upstream (camera/fusion timing).
  - Same profile twice on CODa w1 (OFF orig vs rerun): MOTA 59.2 vs 64.5, which is larger than OFF vs ON
    (59.2 | 51.8 orig, 64.5 | 66.2 rerun). KITTI 0006 OFF | ON MOTA -7.4 | -15.7, recall 42.8 | 43.1.
  - A real identity test needs a tracker-only replay of one recorded detections3d stream with both settings
    (not run; it would be a new step).
- 7 dense KITTI seqs, AC (1 rep) vs SF finals (3 reps), MOTA | recall | max drops | latency median/p90:

  | seq  | SF (r1)                      | AC                          |
  |------|------------------------------|-----------------------------|
  | 0018 | 0.0 / 0.0 / 94.4% / 2150/6050 | -40.7 / 25.6 / 0% / 200/250 |
  | 0009 | 5.1 / 32.3 / 56.0% / 600/1300 | 0.9 / 36.3 / 0% / 150/175   |
  | 0008 | -58.0 / 6.1 / 39.5% / 963/1425 | -73.2 / 8.8 / 0% / 125/150  |
  | 0004 | -10.9 / 11.2 / 29.0% / 275/1475 | -26.6 / 14.5 / 1.6% / 150/475 |
  | 0007 | 14.0 / 40.9 / 28.6% / 225/1300 | 18.0 / 45.8 / 0% / 125/150  |
  | 0019 | 14.6 / 57.0 / 30.2% / 275/1350 | 24.9 / 77.2 / 0% / 150/175  |
  | 0020 | -27.2 / 12.2 / 23.5% / 700/1675 | -30.8 / 9.5 / 19.7% / 625/700 |

  SF r2/r3 are within a few points of r1. Drops vanish on 6/7 (0020 still 19.7%). Recall rises on 6/7. MOTA rises on
  0007 and 0019; it falls on 0018, 0009, 0008, 0004 and 0020: scans that used to be skipped now produce output, mostly FP.
  Latency still > 100 ms everywhere (detections already late).
- sins reinstalled at paper-v1 by the chain (9ea5942); chain NW is running.

## 54. Chain NW result (27/11 22:51 - 28/11 05:26): no camera wait (dbscan fusion_timeout_sec 0.05 -> 0.0), paper-v1 binary

Both arms on sins 9ea5942 (paper-v1). MF = coda_vjsye2i2pcar1lccbma | lab_ucar1lccbma, NW = ..nw (cfg diff only
fusion_timeout_sec, logs/nw_cfg_diff.txt). Reruns picked by selected.json (CODa MF 3, NW 2).
Scripts: eval/scripts/analysis/rq_cmp.py (NO/RES env), eval/diagnostics/nw_fusion_stats.py (in container, read-only);
per-run fusion/YOLO stats in eval/results/dev/nw/fusion_stats.jsonl.

- Latency (rec - stamp of tracks, from the manifests), MF -> NW:
  - CODa: median 102 -> 53 ms, p90 median 150 -> 78; runs with p90 > 100: 27/27 -> 10/27. Drops max 2.2 -> 1.7%.
  - lab: median 88 -> 53 ms, p90 median 110 -> 64; runs with p90 > 100: 18/18 -> 0/18. Drops max 0.2 | 0.2%.
  - Foreign CPU max 59-61% (CODa), 52-54% (lab).
- CODa accuracy (sign test 19/27, rep k vs rep k): e3 all 13/27, testing 13/27, pdprev 15/27. Not a significant
  gain, and no loss either.
  - Pooled MOTA e3 all 58.2 -> 58.6, testing 55.4 -> 56.6, pdprev 46.5 -> 49.8 (+3.3).
  - Per seq e3 all 60.2 -> 58.4, 49.8 -> 50.5, 63.7 -> 64.7; testing 58.3 -> 55.2 on seq 0 (within the MF range: no veto).
- lab (pooled over the 6 seqs, r1/r2/r3), MF -> NW:
  - MOTA 95.6/95.7/91.9 -> 95.1/94.7/95.2;
  - recall D 91.9/93.5/93.6 -> 94.4/94.0/94.7;
  - FP 14/35/35 -> 8/7/4; FN 111/83/193 -> 134/146/133.
  - Seq 1950: 93.7/94.4/83.8 -> 87.6/85.0/87.2.
- What NW loses, as share of fused detections, MF -> NW:
  - with a camera cloud: CODa 1.85 -> 0.33%, lab 18.6 -> 1.1%;
  - camera-only: CODa 1.07 -> 0.22%, lab 11.2 -> 0.65%;
  - carrying a YOLO class: unchanged (CODa 1.66 | 1.61%, lab 0.94 | 0.99%), because late YOLO leaves join the next scan.
- Fusion wait: fused-detection latency CODa 92 -> 52 ms median, lab 85 -> 51, so the camera wait costs ~40 ms per scan.
- YOLO path (image stamp -> recorded 2D detections), median / p90:
  - CODa front 41/96 ms, stereo 55/254 (NW same);
  - lab front 63/77 ms.
  The stereo camera is often > 100 ms late: with any wait, the scan cannot be on time.
- Reading: NW meets the 100 ms rule on lab (0/18 runs over) and on most CODa runs (10/27 p90 over, median 53),
  with accuracy unchanged on CODa and on lab (fewer FP, a few more FN on 1950). Adopting it is a profile change after
  paper-v1, so it needs a dated erratum or a new tag: user decision.

## 55. Persistence and exit-loss causes with --gap 0.5 (28/11, after all chains; deferred from 52), RQ and NW arms

Pooled over the 27 selected CODa dev runs per arm; outputs eval/results/dev/{rq,nw}/<arm>/gap05/ and
gap05_{pers_pool.json,exit_pool.txt}. KM S(1 s) / S(5 s) / median, still agents (any id | same id), identity same rate:

| arm   | still any S1/S5/med     | still same id S1/med | moving any S5 | id exit | id stop | exit losses (other_track_static) |
|-------|-------------------------|----------------------|---------------|---------|---------|----------------------------------|
| rq/MF | 0.60 / 0.33 / 1.4 s     | 0.51 / 1.0 s         | 0.88          | 0.917   | 0.85    | 49 (30)                          |
| rq/RQ | 0.51 / 0.27 / 1.0 s     | 0.42 / 0.4 s         | 0.88          | 0.874   | 0.77    | 55 (25), detection_no_track 5 -> 11 |
| nw/MF | 0.55 / 0.20 / 1.2 s     | 0.40 / 0.5 s         | 0.91          | 0.833   | 0.79    | 60 (37)                          |
| nw/NW | 0.78 / 0.43 / 4.7 s     | 0.69 / 3.5 s         | 0.92          | 0.944   | 0.88    | 53 (30)                          |

- RQ: worse on still agents and identity at gap 0.5 too. It confirms the rejection in 52.
- NW: still agents persist much longer after leaving the camera FOV (median 1.2 -> 4.7 s). Identity at exit is better:
  0.83 -> 0.94; at stop 0.79 -> 0.88. Fewer losses (60 -> 53).
- The two MF arms (same profile, different nights: rq on 6b3563c, nw on paper-v1) differ by ~0.05-0.08 on these
  numbers: that is the replay noise level. The NW gain on still agents (+0.23 S1, +3.5 s median) is well above it.

## 56. Freeze paper-v2 and all finals rerun on v2 (28/11, user "ok" in this session, 13:08 start)

- sins: main fast-forwarded to 220a266, tag paper-v2 (pushed). paper-v1 (9ea5942) untouched.
- Profiles: the 5 v1 profiles + fusion_timeout_sec 0 + track_assignment_components true (jo_sim 7c6c4941). cfgs generated,
  diff vs v1 is exactly those two lines. md5s in eval/results/final_v2/PROFILES.md, cfg copy in eval/results/final_v2/cfg/.
  The v1 cfg md5s were rechecked and are unchanged.
- Build at paper-v2 (installed tracker_node has the switch). eval/scripts/final/final_chain_v2.sh:
  - same order, harness, gate, reps (CODa tuning 5, lab 6, rest 3), requeue and QUIET_P90 as v1;
  - tag S2; outputs NAS derived/sins_final_v2/<ds>, eval/results/final_v2/<ds>;
  - the chain stops if sins is not exactly at paper-v2.
- ETA ~17 h (v1 took 16 h 45 min): Sunday 29/11 ~06:00. Then CPU analyses on v2: persistence gap 0/0.5,
  exit_loss_causes, per_class, latency table per dataset.
- Not queued: KITTI 25-30 m crop, baseline CenterPoint image (separate OKs).

## 57. paper-v2 finals done (28/11 13:08 -> 29/11 02:49, 13 h 40 min) and v1 vs v2 analyses

Chain final_chain_v2.sh finished with no real failure: the "FAILED" strings in the log are only the traced commands,
the v1 log has them too. Selected run per item x rep, as v1. Script eval/scripts/analysis/v1_v2_compare.py,
numbers in eval/results/final_v2/v1_v2_compare.json.

Latency (rec - stamp of tracks) and drops, v1 -> v2:

| dataset | runs | median ms | p90 median (range) | runs p90 > 100 | drops |
|---|---|---|---|---|---|
| CODa 2/3/18 | 27 | 100 -> 26 | 124 -> 50 (26-77) | 22 -> 0 | max 0.3% |
| CODa tuning | 45 | 102 -> 50 | 163 -> 64 (49-151) | 45 -> 5 | max 2.0 -> 1.0% |
| CODa 11/12 | 18 | 122 -> 49 | 172 -> 52 (50-76) | 18 -> 0 | max 0.3% |
| KITTI | 63 | 275 -> 100 | 1250 -> 125 (75-650) | 60 -> 42 | max 94.4 -> 7.4%, runs > 2%: 39 -> 3 |
| DOALS | 24 | 102 -> 26 | 125 -> 27 | 24 -> 0 | 0 |
| JRDB | 18 | 25 -> 17 | 33 -> 25 | 0 -> 0 | max 0.2% |
| lab | 36 | 90 -> 50 | 112 -> 61 (58-63) | 36 -> 0 | max 0.2% |

Accuracy, pooled over items, mean (range) over reps, v1 -> v2:
- CODa 2/3/18: MOTA 55.7 -> 55.6 (55.1-56.2), recall 67.7 -> 67.1, IDSW 223 -> 152.
- CODa tuning: MOTA 57.7 -> 58.6, recall 69.8 -> 70.7, IDSW 211 -> 148.
- CODa 11/12: MOTA 44.3 -> 45.3, IDSW 222 -> 132.
- KITTI (e3): MOTA 3.7 -> -4.5, recall 41.6 -> 44.5, precision 53.1 -> 48.4, IDSW 367 -> 444. Scans that used to be
  dropped now produce output, mostly FP. TrackEval inputs: NAS sins_final_v2/kitti_trackeval_260d806b (68 files, md5 OK),
  not scored (no TrackEval on the lab PC, external PC off).
- DOALS: IoU 59.2 -> 59.1.
- JRDB: MOTA 32.2 -> 31.7, IDSW 3944 -> 4415 (identity at stop 0.848 -> 0.809).
- lab: MOTA 93.7 -> 96.4, recall 95.0 -> 96.6, precision 98.8 -> 99.8, IDSW 3.8 -> 0.7.

Per class, CODa 2/3/18 (eval/diagnostics/per_class.py, 3 reps, eval/results/final_v2/analysis/per_class/), v1 -> v2:
- persons: recall any 76.3 -> 74.9, right class 34.9 -> 35.9, precision 96.0 -> 96.1;
- vehicles: recall any 33.2 -> 42.3, right class 23.0 -> 29.1, precision 69.6 -> 73.4;
- bikes: 10.0 -> 10.4;
- no-class share 54.0 -> 52.1%.

Persistence / identity (persistence.py --gap 0 and 0.5, pooled; still agents any id S(1 s) and median, identity same rate):

| set | gap | still S1 v1 -> v2 | still median s | moving S5 | id exit | id stop |
|---|---|---|---|---|---|---|
| CODa 2/3/18 | 0.5 | 0.69 -> 0.75 | 4.9 -> 4.9 | 0.61 -> 0.67 | 0.86 -> 0.92 | 0.88 -> 0.91 |
| CODa tuning | 0.5 | 0.52 -> 0.81 | 1.3 -> 4.0 | 0.85 -> 0.90 | 0.85 -> 0.91 | 0.82 -> 0.89 |
| CODa 11/12 | 0.5 | 0.63 -> 0.68 | 1.3 -> 3.1 | 0.34 -> 0.40 | 0.86 -> 0.96 | 0.89 -> 0.92 |
| CODa tuning | 0 | 0.30 -> 0.55 | 0.3 -> 1.4 | 0.32 -> 0.35 | | |

- JRDB: no FOV exits (panorama); identity at stop 0.848 -> 0.809.
- exit_loss_causes gap 0.5, losses v1 -> v2: 2/3/18 64 -> 60, tuning 96 -> 90, 11/12 86 -> 79. On unseen 2/3/18,
  other_track_static 16 -> 10. Pools: eval/results/final_v2/analysis/pool_*.
- Reading: v2 meets the 100 ms rule on every set except part of KITTI (42/63, detections already late) and 5/45 CODa
  tuning runs. Accuracy is equal or better everywhere except KITTI MOTA (more FP once scans stop being dropped) and JRDB
  identity (IDSW +12%).

## 58. Official KITTI TrackEval, v1 vs v2 (29/11, user ok in this session; CPU only)

TrackEval JonathonLuiten 12c8791b in venv ~/.venvs/trackeval (numpy, scipy; np.float/int/bool shim as FIDELITY.md DFM).
Kitti2DBox, training split, 21 seqs, Car + Pedestrian, 2D IoU, default settings, identical for v1 and v2. Selected run per
seq x rep (selected.json). Script eval/scripts/analysis/trackeval_kitti.py, numbers in
eval/results/final_v2/kitti/trackeval_official_v1_v2.json. Mean (range) over 3 reps, v1 -> v2:

| class | HOTA | DetA | AssA | MOTA | IDF1 | recall | precision | IDSW |
|---|---|---|---|---|---|---|---|---|
| Car | 20.5 -> 26.1 | 14.6 -> 20.4 | 29.4 -> 33.8 | 10.7 -> 14.0 | 26.2 -> 35.0 | 19.5 -> 29.2 | 70.6 -> 67.1 | 160 -> 213 |
| Pedestrian | 31.6 -> 31.5 | 27.0 -> 27.4 | 37.3 -> 36.9 | 16.3 -> 3.0 | 44.8 -> 40.0 | 40.8 -> 40.2 | 63.9 -> 52.6 | 152 -> 115 |

- Car improves on every score except precision: scans that used to be dropped are now tracked.
- Pedestrian HOTA is unchanged, but MOTA falls 13 points: more pedestrian FP boxes (precision 64 -> 53).
- v1 Car HOTA ~21 matches the provisional number from the external PC.

## 59. KITTI crop test queued and started (29/11 18:27, user ok in this session)

- Profile kitti_tracking_v2c30 (jo_sim ccdc84fb): the cfg diff vs kitti_tracking_v2 is exactly preprocessing and
  static_structures lidar_range_x/y 45 -> 30, cam2 depth_max_value 45 -> 30. Installed on the paper-v2 binary
  (rebuild only installs the cfg).
- 45 m check: bags/replay/lidar_depth_node.py max_depth default 30 m, and run_method.sh does not override it, so the
  projected camera depth was already <= 30 m on v1 and v2. No other 45 m in the harness. Nothing changed.
- eval/scripts/final/chain_c30.sh, run_final.sh unchanged:
  - the 7 dense seqs alternated x3, V1 C1 C2 V2 V3 C3 (V = kitti_tracking_v2 tag KV, C = v2c30 tag KC);
  - then the other 14 seqs x1 crop (against the v2 final r1);
  - NAS sins_final_v2/dev/c30/{V,C}, eval/results/dev/c30/{V,C}.
  - e3 at 40 m by run_final; a 25 m rescore afterwards. Stage ms from the logs.
- ETA ~3 h of runs + ~30 min analysis.

## 60. KITTI 30 m crop test results (chain C30, 29/11 18:27 -> 30/11 00:26)

Script eval/scripts/analysis/c30_compare.py, numbers in eval/results/dev/c30/c30_compare.json; 25 m rescores in
eval/results/dev/c30/{V,C,S2}/e3_r25 (coda_eval, same args as run_final but --range 25). Selected runs (selected.json).
Stage ms = median of the det.log 50-scan windows. e3 = camera-only, mean (range) over reps.

Dense 7 (0018 0009 0008 0004 0007 0019 0020), KV = kitti_tracking_v2 vs KC = v2c30, 3 alternated reps (21 runs each):

| | lat med | p90 med | runs p90>100 | drops max / runs >2% | preproc | dbscan | tracker | MOTA@40 | recall@40 | prec@40 | MOTA@25 | recall@25 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| KV | 125 | 175 | 21/21 | 14.7 / 3 | 51 | 48 | 17 | -5.4 | 44.9 | 47.9 | 14.2 | 60.5 |
| KC | 100 | 150 | 19/21 | 24.6 / 6 | 37 | 52 | 11 | +4.6 | 43.0 | 53.7 | 14.7 | 59.4 |

- Per-seq MOTA KC > KV: 7/7 at 40 m, 4/7 at 25 m.
- At 40 m the crop helps: it removes FP beyond 30 m (precision +6), recall -2.
- At 25 m it is neutral (+0.5, KC range 12.2-16.8 over reps).
- Latency: preprocessing -14 ms and tracker -6 ms, but dbscan is not faster. The 30 m box keeps about 94% of the
  points (0020: 24.7k -> 23.2k).
- 0020 is still the outlier, on both arms: dbscan 98-113 ms (KV) and 111-126 ms (KC), latency median 425-600 ms.
  Drops 6-15% KV, 14-25% KC, also in quiet runs. The crop does not fix it and makes the drops worse there.

Rest 14, KC r1 vs the paper-v2 final S2 r1 (not alternated):

| | lat med | p90 med | runs p90>100 | drops max | MOTA@40 | recall@40 | prec@40 | MOTA@25 | recall@25 |
|---|---|---|---|---|---|---|---|---|---|
| S2 | 75 | 112 | 7/14 | 0.0 | -3.9 | 43.0 | 48.8 | 10.8 | 55.7 |
| KC | 100 | 125 | 10/14 | 3.5 | +2.1 | 39.0 | 52.3 | 12.8 | 54.8 |

- Per-seq MOTA KC > S2: 10/14 at 40 m, 7/14 at 25 m.
- The latency comparison is confounded:
  - KC ran 23:07-00:26 with load1 median 4.8 vs 2.1 for S2;
  - 5/14 KC runs had a foreign GLIM burst (foreign CPU max 177-408%; the gate only checks at start).
  - Do not read the latency increase as a crop effect.

Conclusion:
- The 30 m crop is not a KITTI latency fix: 19/21 dense runs still have p90 > 100 ms.
- The bottleneck on dense scans is the dbscan stage (0020 ~100-125 ms), not the far points.
- Like-for-like accuracy at 25 m is neutral. The 40 m gain is only fewer far FP.
- Not adopted; paper-v2 stays as frozen.
- Load note: during 29/11 evening another user's GLIM job ran in bursts (foreign CPU up to ~400%). The dense-7
  comparison is alternated, so both arms were hit (KV 5, KC 3 runs with foreign max > 150%).

## 61. Paper requests a-d (30/11, laptop): read-only analyses of existing outputs

### (a) DOALS pooling check: eval/scripts/analysis/doals_pooling.py -> eval/results/final_v2/doals/doals_pooling.json

- The baselines were NOT pooled like SINS:
  - doals_eval.py (SINS) = per-scan IoU, mean over the 10 scans of a seq, then mean over the 8 seqs ("scanmean").
  - The external PC's SUMMARY files = TP/(TP+FP+FN) summed over all 80 scans ("pooled").
- Same scans and range: per-seq GT dynamic points in 0.5-20 m match SINS to within 0.06% (M-detector/CPZ) or exactly (Dynablox).
- Recomputed from each method's per-scan TP/FP/FN. doals_eval.py cannot read point labels; the per-scan counts are enough.
- CPZ 0.53 is the 10-sweep run, rule A (pedestrian+cyclist), pooled.

| method (reps) | scanmean (SINS convention) | seqpooled | pooled (SUMMARY) |
|---|---|---|---|
| SINS v2 (3) | 59.1 | 60.4 | 61.0 |
| Dynablox (3) | 82.2 | 82.2 | 83.0 |
| M-detector (3) | 66.6 | 67.4 | 68.5 |
| CPZ 1 sweep A / B (1) | 39.7 / 38.3 | 41.1 / 37.6 | 39.0 / 35.7 |
| CPZ 10 sweep A / B (1) | 54.4 / 53.1 | 55.8 / 52.8 | 52.8 / 50.9 |

Per seq, scanmean %:

| | haupt1 | haupt2 | nieder1 | nieder2 | station1 | station2 | shopv1 | shopv2 |
|---|---|---|---|---|---|---|---|---|
| SINS v2 | 47.8 | 46.3 | 56.3 | 67.3 | 68.0 | 52.6 | 66.0 | 68.1 |
| Dynablox | 85.2 | 80.9 | 74.1 | 87.1 | 82.0 | 80.1 | 82.1 | 86.3 |
| M-detector | 75.0 | 74.6 | 50.9 | 62.3 | 65.9 | 68.7 | 64.3 | 71.1 |
| CPZ10 A | 61.0 | 55.6 | 61.1 | 70.9 | 63.2 | 53.0 | 32.9 | 37.5 |

The ranking is the same under every pooling. In the paper, use one convention for all methods: scanmean (as SINS),
or pooled everywhere (SINS 61.0).

### (b) PD conversion of the CODa 2/3/18 baselines

- state_raw already existed on the NAS (eval_final/coda_new/state_raw). pdprev raw was added here:
  eval/results/final_v2/baselines_pdconv/pdprev_raw[/test]. Config diff vs the stored pdprev is only baseline_state.
- F1 from the summed 'full' confusion (make_final_tables.state_f1). Numbers in baselines_pdconv/pd_conversion_f1.json.

F1 PD (F1 D), all frames:

| method | state debounced | state raw | pdprev debounced | pdprev raw |
|---|---|---|---|---|
| EMMC | 13.9 (96.0) | 9.2 (96.8) | 14.3 (91.9) | 6.4 (92.1) |
| EM | 14.2 (93.2) | 9.3 (94.0) | 8.8 (89.2) | 5.0 (89.8) |
| ST | 27.5 (97.2) | 20.4 (97.7) | 18.3 (93.1) | 12.3 (93.3) |
| CPZ10 | 14.0 (87.0) | 18.1 (88.4) | 9.6 (83.2) | 10.3 (84.6) |
| DFM | 17.7 (40.6) | 11.1 (42.6) | 3.4 (38.6) | 1.8 (40.4) |
| SINS v2, 3 reps | 20.1-21.3 (82.9-83.3) | | 11.6-12.8 (79.4-79.7) | |

Testing frames:

| method | state debounced | state raw | pdprev debounced | pdprev raw |
|---|---|---|---|---|
| EMMC | 10.9 | 4.7 | 11.6 | 3.9 |
| EM | 11.3 | 4.8 | 6.2 | 3.3 |
| ST | 21.9 | 23.5 | 15.8 | 10.6 |
| CPZ10 | 19.4 | 22.2 | 10.6 | 10.0 |
| DFM | 14.1 | 12.5 | 3.0 | 1.6 |
| SINS v2 | 17.7-18.9 | | 9.9-11.1 | |

- Raw lowers PD F1 for EMMC, EM, ST and DFM. It raises CPZ10 a little in the state view (+4 all, +3 testing).
- ST vs SINS on F1 PD, state view, all frames: debounced ST 27.5 > SINS ~20.7; raw ST 20.4, about equal. Testing:
  ST 21.9 / 23.5 > SINS ~18.4.

### (c) Lab baselines with the final lab evaluator

- eval/scripts/analysis/lab_baselines_final.py -> eval/results/final_v2/lab/baselines_final_eval.json.
- Settings: run_own_eval as score_lab, i.e. GT from final_v2/lab/mocap, dyn 0.3, match 1 m, its ROI, t_start none,
  annotated classes person. Alignment: alignment_S2.json (same shared odometry).
- Inputs: the laptop runs F/F2/F3 on the NAS (baselines_ext/<m>/lab_laptop).
- EagerMOT on the lab: no output on the NAS or this PC (it was in the laptop's bags/eagermot_out), so not rescored.
  If the laptop still has eagermot<rep>_<seq>.csv, put them on the NAS and I add the row.

Level full (SINS main), mean of reps:

| method | MOTA | MODA | IDF1 | recall | D P/R/F1 | PD P/R/F1 | false/min |
|---|---|---|---|---|---|---|---|
| SINS v2 (6) | 96.4 (95.4-97.2) | 96.4 | 97.2 | 96.6 | 96.3/94.4/95.3 | 96.2/91.8/93.9 | 0.95 |
| Dynablox (3) | 49.0 | 50.5 | 51.1 | 52.7 | 82.7/96.6/89.1 | -/0/- | 11.0 |
| M-detector (3) | -2.5 | 45.7 | 0.4 | 48.8 | 90.8/98.0/94.2 | -/0/- | 15.1 |
| LV-DOT (3) | -12.7 | 81.8 | 0.4 | 94.9 | 43.4/91.3/58.9 | -/0/- | 65.0 |

- false/min = FP over all GT frames, scored + skipped, which reproduces SINS 0.95. Over scored frames only it is
  SINS 1.14, Dynablox 13.3, M-detector 18.3, LV-DOT 78.6.
- M-detector and LV-DOT have no persistent ids, so IDF1 and MOTA are not meaningful for them; MODA is the number to use.
- In the merged view (moving + still person), recall is the same as in full and P = 100: SINS 96.6, LV-DOT 94.9,
  Dynablox 52.7, M-detector 48.8.
- In dynamic_only, MOTA/MODA: SINS 90.4/90.4, Dynablox 68.0/71.4, M-detector -15.6/81.3, LV-DOT -147/-56.

### (d) JRDB IDSW v1 -> v2: eval/diagnostics/jrdb_idsw_where.py

- The script replays coda_eval's e3 JRDB matching per frame; replay = stored idsw on all 36 runs.
- Events in eval/results/final_v2/jrdb/idsw_events.csv.gz, tables in idsw_where.json.
- 3944 / 4415 are means per rep.
- At almost the same TP (66.2k vs 65.8k): IDSW per 1000 TP 59.5 -> 67.1, IDF1 34.4 -> 32.5.

Where the +471 switches per rep happen:
- Per seq: forbes +124, clark1 +101, tressider2 +91, huangb +68, packard2 +51, clark0 +36. All six go up,
  relative +4% (tressider2) to +31%.
- GT state: still (PD) +321, moving +150.
- Range: 0-5 m +296, 5-10 m +119, 10-15 m +56.
- Robot still (< 0.1 m/s) +265, robot moving > 0.5 m/s +142.
- Crowding (GT within 2 m): even spread, 0: +59, 1: +123, 2-3: +166, 4+: +122. Not crowd-specific.
- Kind of switch:
  - direct handover (GT matched on the previous frame) +332;
  - the old track is gone in that frame +365 (of these, direct and old track gone: +267);
  - swap with a neighbour (old track now on another GT) only +59.
- Near a GT stop/start (D<->PD within 1 s): +85 of 471.
- Camera FOV: JRDB is the 360 panorama, so there is no out-of-FOV split.

Reading: the extra switches are mostly track replacement. A track ends and a new id takes over the same person on the
next frame, mostly still people close to a still robot. They are not identity swaps in crowds. C7 (per-component
assignment) and NW (no camera wait) are the v2 changes that touch track lifetime and association.
Not tested which one; that would be an ablation run.

### KITTI baselines proposal (needs the user's OK in this session; not started)

- The existing dynablox/kitti and mdetector/kitti are the M-detector Figshare protocol (20 odometry seqs, point IoU).
  They are not the 21 tracking seqs, so a new run is needed for our e3.
- Docker images are on this PC: dynablox-noetic:upstream, mdetector-noetic:upstream.
- Estimate:
  - 21 tracking seqs = 8008 scans = 13.3 min of data.
  - Dynablox at 1x: ~15 min per rep. M-detector at 0.25x: ~55 min per rep.
  - 3 reps: ~0.8 h + ~2.8 h.
  - Setup: ROS1 bags from our KITTI inputs, the HDL-64E sensor configs from the Figshare campaign, our KITTI odom
    as the pose source (or FAST-LIO, +1 h). About 2-3 h.
  - Scoring: e3 camera-only 40 m + 25 m, ~0.5 h.
  - Total about 6-7 h on this PC, or ~4 h with 1 rep of M-detector. Disk: 46 GB free.

## 62. KITTI tracking baselines started (30/11 05:15, user ok in this session: "Si, con 3")

- Correction to 61:
  - The external PC's dynablox/kitti and mdetector/kitti ARE on the KITTI tracking training seqs: the 20 of the
    M-detector Figshare release, i.e. tracking 0000 and 0002-0020.
  - But they use FAST-LIO poses and undistorted clouds, have no 0001, and store per-point label files with the
    point-IoU protocol, so they cannot be scored with our e3. A new run is still needed.
- eval/baselines/run_kitti_tracking_campaign.sh (jo_sim 79f32a93): Dynablox x3 (1x) and M-detector x3 (0.25x) on the
  21 seqs.
- Same inputs as SINS (final_inputs/kitti: raw /velodyne_points, shared odometry, T_base_velodyne from <seq>_gt.json).
- Configs:
  - Dynablox: motion_detector_kitti_tracking.yaml = the CODa config (upstream default, max_range 20 m as after the
    06/11 audit) with the HDL-64E model of the external PC's KITTI campaign (2000 x 64, 48.8 deg symmetric).
  - M-detector: kitti_tracking.yaml = upstream kitti0.yaml with only the topics and frame adapted.
- Images: dynablox-noetic:upstream, mdetector-noetic:upstream.
- M-detector records /m_detector/point_out + /odom_velodyne only, for disk. Seq 0000 was the test and also
  recorded frame_out.
- Scoring afterwards: eval/scripts/analysis/kitti_baselines_score.py.
  - e3 camera-only at 40 and 25 m, M-detector clusters >= 20 points.
  - Next to SINS v2 S2 x3, which is rescored at 25 m.
- ETA ~10:00 (~4.7 h). Not a latency run.

## 63. KITTI tracking baselines done; cross-domain ST/EMMC/DFM scored (30/11)

KITTI campaign (62): 126/126 runs (Dynablox and M-detector x3 x 21 seqs), 0 FAILED, no crash.
Bags archived to NAS derived/sins_final_v2/dev/kitti_baselines, md5 verified (126 files). Local copies in bags/{dynablox,mdetector}_out kept (deletion needs the user's OK).
Scoring fix: SINS rerun e3 files are named <tag>_<seq>_rerun.json (crash on 0004 in the first pass).

KITTI e3 camera-only, pooled MOTA, mean of reps (recall / prec):
| range | SINS v2 x3 | Dynablox x3 | M-detector x3 | ST cross-domain x1 |
|---|---|---|---|---|
| 40 m | -4.5 (44.5/48.4) | -23.5 (20.4/33.2) | -150.2 (34.6/18.6) | -24.1 (46.3/39.8) |
| 25 m | 13.5 (59.2/57.5) | -34.9 (30.4/33.2) | -196.1 (46.0/18.8) | -35.8 (68.9/39.8) |
| 20 m | 24.6 (68.0/62.3) | -47.1 (41.1/33.2) | -242.8 (52.2/17.5) | -46.2 (87.2/39.6) |
Per-seq MOTA wins of SINS: vs Dynablox 8, 10, 14 /21 (40, 25, 20 m); vs M-det 20, 19, 19; vs ST 8, 10, 11.
Baselines publish no state: MOTA-all. ST = CenterPoint-CODa + SimpleTrack (Dell, CODa weights, +-21 m detector range).
Out: eval/results/final_v2/kitti_baselines/{e3,e3_r25,e3_r20,summary.json,score.log}.

Cross-domain (Dell, CODa-trained, 1 rep, "CODa-trained, cross-domain"):
- JRDB e3 (range 15, pano ignore), pooled MOTA: SINS 31.7, ST 26.9, Dynablox 7.4, M-det -9.8. SINS per-seq wins vs ST 5/6.
  Matching is 2D, so ST's z drift (clark1) does not matter. eval/scripts/analysis/jrdb_crossdomain_score.py.
- Lab, final mocap evaluator, full-level MOTA: SINS v2 96.4, ST 67.2, EMMC 45.3 (219 false/min), DFM 28.6.
  1945 YOLO topic: present but empty in every message (r1 1898, r2 1903 msgs); 1952 ~10% non-empty. The person stays behind the robot (never in the camera).
  SINS scores 98.3 / 93.4 there with LiDAR-only motion PD; EMMC/DFM ~0: report as "no camera input". eval/scripts/analysis/lab_crossdomain_final.py.
- DOALS point IoU, ST rule A (= B), SINS's doals_eval.py box-to-points rule: scanmean 77.4, pooled 76.4
  (Dynablox 82.2, M-det 66.6, SINS v2 59.1, CPZ 10-sweep A 54.4). Not the external PC's score_boxes_doals.py code.

Pending: YOLO 2D on KITTI for EMMC/DFM (needs the user's OK).
- 63b. EagerMOT (laptop, lab-run, reps a/b/c, baselines_out/eagermot_lab_laptop) with the same final mocap evaluator:
  full MOTA 47.5 (47.5-47.5), MODA 47.6, IDF1 53.9, recall 47.6, false/min 0.00, D P/R/F1 13.2/13.9/13.5, no PD.
  Per seq: 1942 98.5, 1945 0.0, 1947 61, 1949 99.7, 1950 56, 1952 0.0 (no camera on 1945/1952: no output). Inputs ~5 Hz (outputs held <= 0.25 s).

## 64. YOLO 2D on KITTI for the Dell's EMMC/DFM (30/11-01/12, user "sì")
- Offline, the finals' model call (yolo_seg_track_detector, kitti_tracking_v2: yolo26s-seg, 1280, fp16, ByteTrack, 0.5 / bicycle 0.3),
  21 seqs, 8004 images, 52k boxes, ~6 min on the 4060. Image stamp == LiDAR stamp on every frame.
- NAS derived/baselines_ext/crossdomain/yolo2d_kitti/<seq>.csv + README.md + MD5SUMS.txt (verified). Script eval/scripts/analysis/yolo2d_kitti_offline.py.
- Also on the user's OK: the 126 local KITTI baseline bags deleted after re-verifying the NAS md5 (logs dirs kept).

## 65. KITTI cross-domain EMMC / DFM scored (01/12)
Dell, CODa-trained, 1 rep; 3D = ST dets > 0.3, 2D = yolo2d_kitti (64). Pooled e3 MOTA (recall / prec), next to 63:
| range | SINS v2 x3 | DFM | EMMC | ST | Dynablox x3 | M-det x3 |
|---|---|---|---|---|---|---|
| 40 m | -4.5 (44.5/48.4) | **33.5** (43.2/82.8) | -28.0 (49.8/39.3) | -24.1 | -23.5 | -150.2 |
| 25 m | 13.5 | **50.0** (64.4/82.8) | -41.3 | -35.8 | -34.9 | -196.1 |
| 20 m | 24.6 (68.0/62.3) | **63.5** (80.9/83.4) | -47.1 (90.2/39.9) | -46.2 | -47.1 | -242.8 |
Per-seq MOTA wins of SINS vs DFM 1, 1, 3 /21; vs EMMC 9, 11, 12.
bootstrap_claims (reps averaged per seq, cluster = window = seq, 21 clusters, mode full): SINS WORSE than DFM at every range
(diff -38.0 [-55.5, -25.7] at 40 m; -36.5 at 25; -38.9 at 20); comparable to EMMC, ST, Dynablox (CIs include 0); better than M-det.
DFM = best method not trained on KITTI. Caveats: 91 motorbike + 52 dog 2D boxes not passed (class map "motorcycle");
Dell input check: pedestrian 3D centres in a 2D person box only 37% (cars 97%).
Out: eval/results/final_v2/kitti_baselines/{summary.json, score.log, bootstrap_claims.txt}.

## 66. L5 ablation on paper-v2 started; L4 lab velocity (01/12, user "Confermo l'ablation" in this session)
Ablation (eval/scripts/final/chain_ablation_v2.sh): finals' harness, gate, requeue, scoring, 3 reps; sins paper-v2 (220a266), profiles = v2 + ONE switch.
- Arms (tag A2<x>): P persist (track_ablate_persistence), S semdecay (non-YOLO class clearing off), L leafconn (connected leaves off),
  D disocc (min cos 1.01), A anchor (radius -1), M mergebus (merge off + pre-fix box limits; lab: its own indoor 3x3x2.5 / 12 m3),
  G ground grid (lab only), O LiDAR-only (no camera, no YOLO = "DBSCAN + KF" with SINS's tracker), Z ZED only, T stereo only (CODa 0/10).
- Sets: lab 6 seqs (all arms), CODa dev 0/10/16 + unseen 2/3/18 (P S L D A M O), CODa 0/10 windows (Z, T). ~1.3 days + gate waits.
- Out: NAS derived/sins_ablation_v2/<arm>/<ds>, eval/results/ablation_v2/<arm>/<ds>. New folders only.
- Harness erratum (dated 01/12, defaults unchanged = finals' commands, dry-run checked): run_final.sh knobs CODA_RUN, LAB_ADAPTER, LAB_V2;
  bags/replay/run_coda.sh STEREO_ONLY=1 (default off; snapshot eval/scripts/final/run_coda_replay_snapshot.sh, bags/ is not versioned).
- Scoring jobs only in gaps: touch bags/final_scratch/ablation.pause (the chain waits between arms).
L4 lab velocity, derived (0.5 s causal) on the final evaluator's predictions (velocity_lab_baselines.py), speed err median / p90, heading median, still spurious:
SINS v2 (laptop, 36 runs) 0.086 / 0.214, 6.0 deg, 2.5% (own Kalman 0.101 / 0.223, 7.9 deg); ST 0.096 / 0.246, 8.9, 6.0%; EMMC 0.103 / 0.254, 8.5, 5.3%;
EagerMOT 0.105 / 0.236, 7.9, 0.8% (matched only 15% of moving rows); DFM 0.129 (8.8% matched); Dynablox 0.134 / 0.355, 11.6, 11.3%;
LV-DOT and M-detector: per-frame ids, no derived velocity.

## 67. D1 motofix and D2 ST repeat scored (01-02/12, scoring of existing outputs only, in the gap after ablation arm P)
- Ablation arm P (lab, 18 runs): no FAILED, no requeue, first manifest profile lab_abl2_persist, drops 0, latency 56/68 ms. Chain paused via
  bags/final_scratch/ablation.pause for the scoring below, resumed after (arm S lab).
- D1 (Dell, EMMC/DFM KITTI with the motorbike/dog class-map fix, baselines_ext/crossdomain_motofix): kitti_baselines_score.py with the new
  knobs KB_XD=crossdomain_motofix KB_OUT=eval/results/final_v2/kitti_baselines_motofix (defaults unchanged); unaffected JSONs copied from
  kitti_baselines/, only EMMC/DFM rescored. The 3 changed CSVs (EMMC 0013/0015, DFM 0013) differ in 9 rows, score column only:
  every EMMC/DFM metric identical at 40/25/20 m (pooled and per seq). kitti_baselines/ (6e274a25) stays the reference.
- D2 (Dell, ST repeat, baselines_ext/crossdomain_rep2/ST): eval/scripts/analysis/crossdomain_rep2_score.py, same scorer and args as run 1,
  new folders kitti_baselines_rep2/, jrdb_crossdomain_rep2/, doals/crossdomain_st_rep2/, summary final_v2/crossdomain_rep2_summary.json.
  KITTI MOTA -24.11 both runs at 40 m (also 25/20 m, every seq identical); JRDB MOTA 26.87 -> 26.84 (max |seq diff| 0.06);
  DOALS IoU scanmean 77.44 both, pooled 76.35 -> 76.36 (max |seq diff| 0.06); lab CSVs byte-identical (Dell). ST's GPU
  non-determinism does not move any reported number.

## 68. L5 ablation: lab arms done (01-03/12); CODa arms running
- 8 lab arms x 6 seqs x 3 reps, chain_ablation_v2.sh: P S L D A M G O all done (03/12 02:58), 144 runs + 2 automatic reruns
  (S 1952 r1/r2, rerun_needed by the harness; reruns clean). Latency median 51-65 ms, drops <= 0.17%. No FAILED.
  The P -> S gap lasted 22 h (01/12 14:27 -> 02/12 12:07): the pause file stayed in place until the end of the D1/D2 scoring. That cost
  time, not data.
- QUICK LOOK, not the paper numbers: in-place run_own_eval scores, each arm aligned on its own tracks, dyn-speed 0.3, pooled over 6 seqs,
  mean (range) of 3 reps. Reference: S2/S2r2/S2r3 from the same evaluator = 96.1 (95.4-97.2). The paper's 96.4 uses the final evaluator
  with alignment_S2.json; the bootstrap vs S2 with the final evaluator comes after the chain (no heavy scoring during runs).
  P persist -0.4 | S semdecay +0.7 | L leafconn +0.1 | D disocc +0.5 | A anchor -2.1 (1947 -7.5; reps 90.3-97.4) | M mergebus -0.8 |
  G grid ground +0.7 | O LiDAR-only 59.6 (-36.5).
  All except A and O lie inside S2's rep range (1.8 points): the lab cannot separate those switches (6 seqs, 1-3 persons).
- O (LiDAR-only) per seq: 1942 and 1949 MOTA 0 (0 predictions). Their GT is PD only: the person never moves, and with no camera a track
  gets no class, so it can only be PD after moving (motion-earned PD, 20 ticks). 1945 99.5, 1952 ~93 (persons moving behind the robot,
  as on the finals). 1947 58.4 and 1950 ~68: PD recall 0.43-0.46. Zero FP in every O run. This is the expected behaviour of the design,
  not a fault.

## 69. L5: CODa LiDAR-only arm O done (03/12 06:02)
- dev (9 windows) and unseen (2/3/18, 9 windows) x 3 reps, run_coda_lidaronly.sh, profile coda v2. No FAILED.
- Quick look, e3 pooled MOTA / recall / precision, mean of 3 reps, rerun files where present (not the selected.json rule; that comes in the
  final bootstrap):
  - dev: S2 59.1 / 70.6 / 87.2 vs O 53.0 / 58.6 / 91.9, i.e. MOTA -6.1, recall -12, precision +4.7.
  - unseen: S2 55.6 / 67.1 / 86.5 vs O 53.7 / 63.6 / 87.3, i.e. MOTA -1.9, recall -3.5.
- Reading: on CODa the cameras add recall (persons they classify and keep as PD); the LiDAR-only "DBSCAN + KF" reference with SINS's
  tracker is close on the unseen windows. The gap is much smaller than on the lab (-36.5), where the standing persons need a class.

## 70. L5 ablation DONE (04/12 21:31) and scored vs S2 with the final evaluators
- Chain complete: resume 2 (04/12 08:55-21:31) ran the S coda requeue, L/D/A/M dev, Z and T. Counts on the NAS sins_ablation_v2:
  every dev/unseen arm 27 runs (+ reruns), lab arms 18, Z and T 24. No FAILED, no disk stop; the 74 "BrokenPipeError" lines are
  the harmless print-pipe message also present in the finals' log. Requeue files empty. Power profile back to balanced.
- Loaded runs kept by the selected.json rule (orig and rerun both flagged p90 > 1.5 x quiet, better-gated kept): CODa w1 of
  A (r1-r3), D (r2, r3), M (r1-r3). w1 under foreign load on 04/12; listed in the summary.
- Scoring: eval/scripts/analysis/ablation_v2_score.py (pure analysis of the JSONs run_final wrote). CODa e3 'merged' as in
  make_final_tables.py, reruns per NAS selected.json, S2 = final_v2/coda{,_new}/e3 S2/S2r2/S2r3; lab = mocap summary.json
  (alignment per tag, 1 m, dyn 0.3), S2 = final_v2/lab/mocap 6 reps. Statistics = bootstrap_claims rule (reps averaged per
  window, exact sign + permutation, window-cluster bootstrap only with >= 10 windows, i.e. only on CODa dev+unseen pooled).
  -> eval/results/final_v2/ablation/ablation_v2_summary.json, copy on the NAS sins_ablation_v2/scores/.
- Pooled MOTA, arm vs S2 (diff; 95% CI on CODa all 18 windows; verdict):
  | arm | lab (S2 96.4) | CODa dev (59.1) | CODa unseen (55.6) | CODa all (57.2), CI, verdict |
  | P persistence off | 95.7 (-0.6) | 61.2 (+2.1, 8/9 windows, exact p 0.04/0.01) | 55.4 (-0.2) | 58.0 (+0.8) [-0.0,+2.0] comparable |
  | S semantic decay off | 96.8 (+0.4) | 49.1 (-10.1) | 54.8 (-0.9, 8/9 worse) | 52.2 (-4.9) [-9.9,-1.7] WORSE |
  | L leaf connectivity off | 96.2 (-0.2) | 58.7 (-0.5) | 55.1 (-0.5) | 56.7 (-0.5) [-1.7,+0.5] comparable |
  | D disocclusion off | 96.6 (+0.2) | 55.2 (-3.9) | 53.2 (-2.4) | 54.1 (-3.1) [-5.4,-1.6] WORSE |
  | A static anchor off | 94.0 (-2.3, 0/5 better, p 0.06) | 59.4 (+0.3) | 56.3 (+0.6) | 57.6 (+0.5) [-0.6,+2.0] comparable |
  | M mergebus | 95.2 (-1.1) | 58.0 (-1.1) | 55.7 (+0.1) | 56.7 (-0.4) [-1.4,+0.9] comparable |
  | G grid ground (lab) | 96.7 (+0.4) | - | - | - |
  | O LiDAR-only | 59.6 (-36.8) | 53.0 (-6.1) | 53.7 (-1.9) | 53.4 (-3.8) [-8.2,+1.4] comparable |
  | Z ZED only (seqs 0+10, 8 windows; S2 54.3) | - | 51.1 (-3.2) comparable | | |
  | T stereo only (seqs 0+10, 8 windows; S2 54.3) | - | 59.2 (+5.0, 5/8, p 0.73/0.09) comparable | | |
- Reading:
  - Two switches are significant on CODa: semantic decay (-4.9; FP about 3x S2 on w1, 10_w1, 10_w4 in every rep, FN unchanged:
    without decay a once-classified static object keeps its class and is reported) and disocclusion (-3.1, worse in 15/18 windows).
  - Lab: no arm is separable from S2 except O (persons standing still need a class: 1942/1949 at 0, see 68); A -2.3 is 0/5 better
    but p 0.06 (6 seqs). The lab cannot resolve the other switches.
  - P (persistence off) is +2.1 on dev (exact tests p < 0.05 on 9 windows) but -0.2 on unseen; pooled CI touches 0: comparable.
    Persistence's purpose is identity after FOV exit, not MOTA; its effect belongs to the persistence/identity view (L2 HOTA).
  - LiDAR-only: -3.8 pooled, CI includes 0 (dev -6.1, unseen -1.9); recall is what the cameras add.
  - Camera swap on seqs 0/10: stereo-only 59.2 vs both cameras 54.3 vs ZED-only 51.1, 8 windows, not significant. Not a tuning
    signal (no profile change after the freeze); reported as is.

## 71. L5 extra scoring for paper 05/06 (laptop request 05/12; analysis only, no runs)
- eval/scripts/analysis/ablation_v2_extra.py -> final_v2/ablation/ablation_v2_extra.json (+ per-run persistence_g0.5/), NAS
  sins_ablation_v2/scores/. persistence.py now also writes the GT agent id ('gid') in each exit/identity record (additive; the
  summaries are unchanged), to count distinct agents. persistence --gap 0.5 recomputed from the NAS run bags for P and S2
  (108 runs, same code); GT/odom from derived/coda_windows. Lab: no camera-FOV flag in the mocap GT, so no out-of-FOV persistence.
- Persistence after a camera-FOV exit, gap 0.5, KM any id, S(2 s)/S(5 s); n = exit events over 3 reps (distinct GT agents):
  | split | arm | moving | still | identity same exit / stop | PD F1 pdprev (e3) |
  | dev | S2 | 0.97/0.90, 72 (23) | 0.74/0.42, 59 (18) | 0.93 / 0.94 | 44.9 (52.8) |
  | dev | P | 0.95/0.89, 72 (23) | 0.60/0.35, 58 (19) | 0.91 / 0.93 | 38.1 (51.7) |
  | unseen | S2 | 0.74/0.67, 134 (44) | 0.75/0.50, 15 (5) | 0.92 / 0.91 | 12.4 (22.5) |
  | unseen | P | 0.72/0.68, 135 (44) | 0.55/0.23, 16 (6) | 0.95 / 0.89 | 10.6 (21.0) |
  | all | S2 | 0.82/0.75, 206 (67) | 0.75/0.44, 74 (23) | 0.93 / 0.92 | 33.5 (48.0) |
  | all | P | 0.80/0.75, 207 (67) | 0.59/0.32, 74 (25) | 0.93 / 0.90 | 28.3 (46.8) |
- Paired test across windows (share of exits still matched at 2/5 s, P - S2, exact sign + permutation): moving, all, 11 usable
  windows: no significant difference (most windows identical). Still: only 3 (dev), 2 (unseen), 5 (all) windows have usable
  still exits in both arms: n too small to claim a difference. Direction: P lower on still agents in every split (S(2 s)
  -0.14/-0.20/-0.16) and on pdprev PD F1 (-6.8/-1.8/-5.2), but it rests on 18-25 distinct still agents.
- State F1 and false reports per minute (mean of reps; false/min = FP box-frames of e3 merged / (frames/10/60), CODa 10 Hz checked):
  | arm | lab D / PD / false/min | CODa dev D / PD / fpm | unseen D / PD / fpm | all D / PD / fpm |
  | S2 | 95.3 / 93.9 / 1.1 | 90.4 / 53.3 / 329 | 83.1 / 20.7 / 473 | 86.0 / 48.4 / 397 |
  | P | 95.0 / 92.9 / 1.0 | 90.4 / 52.0 / 273 | 82.8 / 19.3 / 469 | 85.8 / 47.1 / 365 |
  | S | 95.3 / 94.4 / 1.5 | 90.4 / 58.1 / 699 | 82.9 / 20.9 / 502 | 85.9 / 52.7 / 607 |
  | L | 95.6 / 94.0 / 1.5 | 90.4 / 52.5 / 343 | 82.9 / 20.4 / 479 | 85.9 / 47.8 / 407 |
  | D | 95.4 / 94.3 / 1.9 | 90.7 / 50.7 / 438 | 83.7 / 18.6 / 638 | 86.5 / 45.4 / 531 |
  | A | 95.5 / 92.2 / 2.5 | 89.8 / 52.2 / 288 | 83.0 / 19.9 / 444 | 85.7 / 47.2 / 361 |
  | M | 95.2 / 93.0 / 1.7 | 89.8 / 47.4 / 300 | 83.0 / 19.6 / 474 | 85.7 / 43.0 / 382 |
  | O | 93.8 / 40.1 / 0.0 | 89.0 / no PD output / 164 | 79.3 / 6.0 / 419 | 83.2 / 1.5 / 283 |
  | G | 94.1 / 93.6 / 1.4 | - | - | - |
  S keeps more PD (PD F1 +4.3 overall) at about 1.5x the false reports; D's MOTA loss is false reports (+34%). O dev: no PD
  output at all (F1 undefined, i.e. 0).

## 72. Paper L1 + A9: CODa tables SINS v2 vs baselines, pdprev on 2/3/18, HOTA / recall / precision / IDSW (laptop queue 05/12)
- eval/scripts/analysis/paper_a9_tables.py -> final_v2/analysis/a9_tables.json (make_final_tables pooled() and verdict(), merged
  level; + pooled IDSW, false/min, annotated frames). Analysis only.
- HOTA for the dev and 11/12 baselines: EMMC, Dynablox, M-detector rescored 05/12 (final_v2/analysis/a9_rescore, current
  coda_eval, args from the stored config of each JSON); fp/fn/idsw/num_gt identical in all 90 files. EM, ST, DFM, LV-DOT dev
  outputs are not on this PC or the NAS: their dev/11-12 HOTA stays n/a (laptop may have them).
- Annotated frames: unseen 2/3/18 2090 (testing split 293); dev 2377 (337); 11/12 1568 (220). GT objects (e3): 15749 / 12531 / 9957.
- L1, pdprev on 2/3/18 (all frames), mean of reps: MOTA / HOTA / IDF1 / recall / precision / IDSW / F1 D / F1 PD:
  | SINS v2 | 44.5 / 47.7 / 58.7 / 53.4 / 86.8 / 153 / 79.6 / 12.4 |
  | SINS v1 | 44.5 / 47.5 / 57.0 / 53.7 / 86.9 / 229 / 79.8 / 12.2 | comparable 4/9 |
  | EMMC | 53.7 / 54.9 / 65.3 / 71.9 / 81.2 / 311 / 91.9 / 14.3 | comparable 3/9 |
  | EagerMOT 1 cam | 48.9 / 53.7 / 61.8 / 66.1 / 80.7 / 291 / 89.2 / 8.8 | comparable 3/9 |
  | ST (CenterPoint CODa) | 45.0 / 54.2 / 66.3 / 73.1 / 72.9 / 186 / 93.1 / 18.3 | comparable 5/9 |
  | CPZ10 | 15.4 / 40.7 / 53.0 / 60.7 / 58.0 / 263 | SINS better 8/9 |
  | DFM | 17.7 / 30.3 / 31.8 / 20.4 / 89.2 / 42 | SINS better 9/9 |
  | Dynablox | 6.0 / 30.8 / 34.3 / 56.5 / 54.6 / 731 | SINS better 9/9 |
  | M-detector | -45.0 / 5.0 / 1.3 / 50.9 / 51.8 / 9852 | SINS better 9/9 |
  (CPZ1 and LV-DOT have no pdprev JSONs on the NAS.)
- Dev (9 windows) e3: SINS v2 58.6 / HOTA 56.3 / IDF1 67.3 / rec 70.7 / prec 86.6 / IDSW 148; EMMC 57.5 / 62.0 / 71.3 / 74.9 / 82.2 / 146;
  EM 52.1 / n/a / 67.7 / 69.2 / 81.3 / 143; ST 52.1 / n/a / 72.9 / 76.2 / 76.3 / 55; CPZ10 23.9 / 45.5; CPZ1 -22.7 / 25.9;
  DFM 19.2 / n/a / 32.8 / 20.1 / 96.5 / 19; Dynablox -45.5 / 28.9 / 27.3 / 59.8 / 36.9 / 405; M-detector -84.0 / 4.9 / 1.1 / 58.7 / 39.7 / 6729.
- Exposed 11/12 (6 windows) e3: SINS v2 45.3 / 48.1 / 59.6 / 60.2 / 81.6 / 132; EMMC 71.4 / 61.0 / 74.1 / 91.5 / 83.0 / 137;
  EM 48.1 / n/a / 61.2 / 63.3 / 81.5 / 78; ST 58.0 / n/a / 75.3 / 92.8 / 73.0 / 46; DFM 35.6 / n/a / 50.0 / 38.0 / 95.2 / 53;
  LV-DOT 0.0 / n/a / 0.1 / 2.5 / 98.4 / 245; Dynablox -86.7 / 21.7 / 24.8 / 58.0 / 29.5 / 608; M-detector -76.0 / 5.3 / 1.7 / 54.6 / 39.2 / 4576.
  Testing-frame variants of every table are in the JSON.

## 73. Paper A6: lab per-state analysis on the S2 finals (laptop queue 05/12)
- eval/scripts/analysis/lab_a6_states.py -> final_v2/lab/a6_states.json (+ a6_timeline_20260519_1952.csv). Final lab evaluator
  (harness evaluate, full, 1 m, ROI/t_start of the summary, annotated classes person); SINS 6 reps, baselines F/F2/F3 or R1.
  Per-frame pass uses evaluate()'s own sampling, ignore rule and frame mask: its FP and frame totals are asserted equal to
  evaluate() for every run. Overall MOTA/IDF1/false-min equal final_v2/lab/{baselines,crossdomain}_final_eval.json.
- SINS v2 (mean of 6 reps): MOTA 96.4, IDF1 97.2, false/min 1.1, MCC (matched D/PD) 0.925.
  D: P 96.3 / R 94.4 / F1 95.3; PD: P 96.2 / R 91.8 / F1 93.9. Static: no GT row is static (lab GT = persons) and the evaluator
  scores only D/PD predictions, so S has no P/R/F1.
  Pooled confusion, 6 reps (GT row -> pred D / PD / missed): D 7391 / 343 / 96; PD 282 / 8729 / 499.
- Camera FOV (HFOV 89.6 deg, range 6 m, fov_eval.py definition), SINS v2: inside recall 97.5, label right 95.3, PD right 96.4,
  D right 84.2, false/min 0.1 | outside recall 95.7, label right 90.9, PD right 76.3, D right 95.4, false/min 1.1.
  Outside the camera a still person keeps PD 76% of the time (inside 96%).
- Identity across stops (GT D -> PD): SINS 11 stops x 6 reps, 0 censored, same id 100%.
- Baselines (publish D only, so PD recall 0 and MCC undefined; label right = share of person frames with the right state):
  | method | MOTA | IDF1 | false/min | D P/R/F1 | in: recall / label right | out: recall / label right | stops same (n) |
  | LV-DOT | -12.7 | 0.4 | 78.5 | 43.4/91.3/58.9 | 99.2 / 8.8 | 91.1 / 69.3 | 0% (11, no persistent ids) |
  | Dynablox | 49.0 | 51.1 | 13.3 | 82.7/96.6/89.1 | 17.2 / 8.3 | 83.4 / 74.1 | 100% (10) |
  | M-detector | -2.5 | 0.4 | 18.3 | 90.8/98.0/94.2 | 8.1 / 7.6 | 83.9 / 75.9 | 0% (points, no ids) |
  | ST (CenterPoint CODa) | 67.2 | 71.9 | 0.0 | 62.4/93.0/74.7 | 30.7 / 3.1 | 98.8 / 75.5 | 100% (9) |
  | EMMC | 45.3 | 59.8 | 219.4 | 52.4/95.8/67.8 | 64.3 / 6.3 | 98.3 / 75.2 | 90.9% (11) |
  | DFM | 28.6 | 42.2 | 0.6 | 10.3/6.6/8.0 | 61.9 / 5.9 | 0.5 / 0.5 | 100% (2) |
  | EagerMOT | 47.5 | 53.9 | 0.0 | 13.2/13.9/13.5 | 97.9 / 8.7 | 4.1 / 4.1 | 100% (3) |
  Inside the FOV the persons are mostly standing (PD rows 1219 of 1340 per rep); a D-only method finds them as D or not at all.
- Timeline CSV (seq 1952, most GT state changes: 7): t_s, gt_id, gt_state, in_fov, sins_state (missed if unmatched), sins_id; S2 rep 1.

## 74. Paper A3: velocity accuracy on KITTI and JRDB; lab numbers confirmed (laptop queue 05/12)
- eval/scripts/analysis/velocity_kitti_jrdb.py; velocity_eval.py got --camera-only/--cam-json/--extra-ignore (defaults off: CODa
  and lab unchanged) so KITTI is scored in the e3 view (camera-only, 40 m) and JRDB in its e3 view (15 m, pano ignored).
  Pooled -> final_v2/velocity/{kitti,jrdb}_<method>_pooled.json; per-run JSONs (66 MB, matched pairs) on the NAS
  sins_final_v2/velocity_runs/, not in git. SINS v2 3 reps (rerun per selected.json); baselines 1 rep. No baseline CSV has
  vx,vy: they have 'derived' only (causal 0.5 s displacement, same for every method).
- Speed error median / p90 [m/s], heading error median [deg], spurious motion (GT still, pred > 0.3 m/s), coverage
  (GT-moving rows matched / with a velocity):
  | KITTI SINS v2 own | 0.128 / 0.639 | 3.7 | 62.2% | 48.9 / 48.9 |
  | KITTI SINS v2 derived | 0.138 / 0.625 | 4.2 | 57.8% | 48.9 / 44.2 |
  | KITTI ST derived | 0.096 / 0.376 | 3.1 | 31.9% | 51.9 / 48.8 |
  | KITTI EMMC derived | 0.111 / 0.422 | 3.4 | 41.3% | 55.1 / 51.3 |
  | KITTI DFM derived | 0.099 / 0.372 | 3.1 | 38.5% | 48.3 / 43.3 |
  | JRDB SINS v2 own | 0.103 / 0.306 | 5.9 | 17.1% | 53.7 / 53.7 |
  | JRDB SINS v2 derived | 0.110 / 0.323 | 6.3 | 17.5% | 53.7 / 48.4 |
  | JRDB ST derived | 0.146 / 0.546 | 8.2 | 25.4% | 52.1 / 50.1 |
  KITTI SINS own by GT speed: 0.3-1 m/s 0.164 (heading 8.0), 1-2 0.099 (4.3), 2-5 0.248 (2.3), >= 5 0.478 (1.6).
  KITTI "still" is mostly parked cars: SINS's spurious motion there (median predicted speed 0.45 m/s) is the partial-view
  centroid slide diagnosed in K3 (8cef395d), not a scoring artefact; the CODa-trained box detectors give fuller boxes.
- Lab numbers the paper cites, confirmed from final_v2/velocity/lab_sins_v2_pooled_36runs.json (6 seqs x 6 reps):
  coverage 99.3% matched-moving (own); derived speed error median 0.086 m/s, heading 6.0 deg, spurious 1.8%;
  own (Kalman) speed error median 0.101 m/s, heading 7.9 deg (own spurious 2.5%). Label each number as own or derived.

## 75. Paper A8 map experiment: NOT done, needs new runs (laptop queue 05/12)
- The tooling exists (eval/scripts/run_glim_map.sh -> eval/map_eval.py -> eval/map_table.py: ghost voxels, static kept), but the
  only map runs are campaign r9a (eval/results/map_r9a_*.json, 26/10, pre-SINS-v2 detectors). No GLIM map bag exists for the
  paper-v2 S2 obstacles (searched the NAS derived/ and bags/). A paper-v2 table needs new GLIM replays per seq x variant
  (none, none2, SINS D, SINS D+PD, Dynablox, LV-DOT): new runs, so it waits for the user's OK in the lab session.

## 76. Xu RGB-D baseline on the lab, final evaluator (laptop queue 05/12, L7 item 5)
- eval/scripts/analysis/lab_xu_final.py (executes lab_baselines_final.py's header verbatim: same evaluator, options, aggregation)
  -> final_v2/lab/xu_eval.json. Inputs NAS baselines_ext/xu/lab_laptop/xu{F,F2,F3}_<seq>.bag (18), topic
  /onboard_detector/dynamic_bboxes, ids not persistent (as LV-DOT).
- full: MOTA -1.9 (all 3 reps), MODA 3.9, IDF1 0.2, recall 5.9, false/min 12.0, D F1 5.4-5.9. dynamic_only: MOTA -14.0
  (-14.7..-13.6), recall 3.2, false/min 38.5. merged: as full.
- Sanity: the detector ran for the whole sequences (no errors in detector.log; /onboard_detector/tracked_bboxes 3-4.4 boxes per
  message in 1942/1950), but it flags very few as dynamic (dynamic_bboxes non-empty in 23/1954 messages on 1942, 187/1798 on
  1950). A measured near-zero, like LV-DOT outdoors, not a pipeline failure.
- Extrinsic residual after ICP on the lab: never measured against a reference. What exists: the SINS lab final logs
  (sins_final_v2/lab/*/det.log, calibration_icp_node) report per accepted ICP solve an inlier fraction 0.475-0.478 and an
  optimiser cost (no unit, not a residual in m); the 5 accepted solves of 1942 r1 spread by 1.4 / 4.1 / 5.5 cm in
  translation and 0.6 / 3.0 / 0.2 deg in roll/pitch/yaw (repeatability, not accuracy).

## 77. Paper A8 map on paper-v2 DONE (user OK 05/12 in the lab session) + extras + internal baseline v1
- eval/scripts/final/run_map_v2.sh (a90a9be9): GLIM alone (run_glim_map.sh, map_eval.py unchanged = r9a protocol) per lab seq x
  none / none2 / v2d (S2 r1, DYNAMIC) / v2dpd (S2 r1, D+PD, deployed) / Dynablox F / LV-DOT F; 36 runs 18:40-20:34, all gate quiet
  (foreign load), inputs filtered locally (LiDAR, IMU, static TF). Map bags on NAS sins_map_v2/<seq> (md5-verified; the GLIM
  config symlinks cannot live on the NAS, listed in SYMLINKS.txt), local scratch removed.
- final_v2/map/map_v2_<seq>.json, eval/tables/map_v2.csv (map_table.py --campaign v2). Ghost voxels summed over 6 seqs,
  person removed vs none, static kept (vs none, 1.5 m from the person's path) mean / min:
    none 23216 (0%) | none2 23218 (GLIM noise, static kept 98.6 / 98.1)
    SINS v2 D 5132 (77.9%) 97.4 / 95.5 | SINS v2 D+PD 2609 (88.8%) 97.5 / 96.2
    Dynablox 3221 (86.1%) 98.7 / 98.3 | LV-DOT 3435 (85.2%) 98.2 / 96.5
  r9a (26/10) for reference: v2dpd 91.4%, v1dpd 83.1%, Dynablox 86.1%, LV-DOT 90.5%. 1942 and 1949 have few ghost voxels
  (still person; none 141 / 183); Dynablox publishes nothing on 1942 and 1949 (all 3 reps), so its map there = none.
- Extras (eval/scripts/analysis/map_extras_v2.py -> final_v2/map/map_extras_v2.json): static kept excluding 0.8 m (instead of
  1.5 m) of the person's path: none2 98.7, D 96.6, D+PD 96.5 (min 94.8), Dynablox 98.0, LV-DOT 97.2. Frame-wise masking
  baseline (S2 boxes per scan) and mocap ORACLE: NOT valid post hoc, off by default: the S2 boxes sit 0.37-0.5 m from the
  nearest scan point with either transform (GLIM per-scan pose vs shared EKF odometry), raw boxes contain no points. A valid
  version = 2 more GLIM variants (BBOX rejection, frame-wise: no margin / buffer / velocity inflation; oracle = mocap boxes),
  12 runs (~40 min): needs the user's OK. DUFOMap not installed: skipped.
- Internal baseline v1 (jo_detector, own_r9a/<seq>/v1/tracks.csv, laptop run 14/10, 1 rep, commit e2bd34ae dirty, raw bags gone):
  eval/scripts/analysis/lab_v1_internal.py (A6 evaluator verbatim) -> final_v2/lab/v1_internal_eval.json. MOTA 82.6, IDF1 60.2,
  recall 92.1, false/min 51.7, IDSW 27, MCC 0.894, D F1 92.1, PD F1 89.6, out-of-FOV PD correct 60.9. Pooled counts equal the
  r9a scoring exactly; GT byte-identical. v1 also publishes STATIC tracks (~75% of its rows).

## 78. K2 / U3: KITTI real-time profile kitti_tracking_v2pbjgft, 3 reps on the lab (user OK 06/12 in this session)
- sins f82f5d4 tagged paper-v2-krt (erratum in final_v2/PROFILES.md, cfg md5 be11bdd9..., copy final_v2/cfg/). Chain
  eval/scripts/final/chain_krt.sh, run_final.sh harness unchanged, tag KRT, 21 seqs x 3 reps 16:30-19:36, all gates quiet, 0 reruns;
  sins rebuilt at paper-v2 (220a266) at the end. NAS sins_final_v2/kitti_rt (63 runs).
- First start (16:26) stopped at 0000 r1 by run_sanity "no YOLO detections topic in the bag": run_kitti.sh never records the YOLO
  topic (S2 KITTI finals predate the check). YOLO ran (det.log); chain restarted with SANITY_NOYOLO=1 (other checks kept). The
  stopped run is in bags/final_scratch/kitti_krt_failed_sanity/ (not used). All 63 det.log: no exception, YOLO-matched tracks
  in every run (min 8 lines, 0012).
- Latency (manifests): median of medians 50 ms, p90 max 100, 0/63 runs p90 > 100 ms, max drops 0.37% (S2 on this PC: see 52).
- eval/scripts/analysis/kitti_rt_score.py -> final_v2/kitti_rt/krt_summary.json. Pooled MOTA (merged), mean of 3 reps, KRT vs S2,
  verdict (sign + permutation over 21 seqs, seq bootstrap):
    e3 40 m  -6.3 (-7.3..-5.8) vs -4.5 | HOTA 32.3 / 32.5 | IDF1 39.2 / 40.6 | F1 D 60.8 / 61.0, PD 41.7 / 44.6 | comparable,
             KRT better on 5/21, p_sign 0.027, p_perm 0.085, CI [-5.1, 0.0]
    e3 25 m  10.1 vs 13.5 | HOTA 39.7 / 40.2 | comparable (7/21, p_perm 0.033, CI [-9.0, -0.5])
    e3 20 m  20.7 vs 24.6 | HOTA 44.9 / 45.3 | comparable (7/21, p_perm 0.064, CI [-11.6, -0.2])
    state -9.4 vs -7.5 ; pdprev = e3 (as S2). IDSW KRT 503-553 vs S2 414-487 (40 m).
  So the real-time profile costs ~2-4 MOTA points on KITTI, mostly identity switches and PD F1; by the declared rule not a
  significant difference (tests do not agree), but the CI at 25/20 m is entirely below 0.
- Official TrackEval (trackeval_official_krt.json), KRT vs S2 mean of 3 reps: Car HOTA 25.0 / 26.1, MOTA 12.3 / 14.0, IDF1 33.1 /
  35.0, IDSW 251 / 213; Pedestrian HOTA 32.3 / 31.5, MOTA 4.5 / 3.0, IDF1 42.2 / 40.0.
- Velocity (final_v2/velocity/kitti_SINS_KRT_pooled.json; per-run on NAS velocity_runs/kitti): own speed error median 0.128 (S2
  0.128), heading 3.9 deg (3.7), still spurious 65% (62%); derived 0.139 (0.138).

## 79. KITTI claims with SINS = KRT vs every baseline (laptop request 06/12, scoring only)
- eval/scripts/analysis/kitti_rt_claims.py -> final_v2/kitti_rt/bootstrap_claims_krt.{txt,json}: bootstrap_claims.py as
  kitti_baselines (--cluster window --mode full, 10000, seed 0), M-detector with the Dell's 2 complete reruns substituted.
  Control S2 vs M-detector reproduces the Dell's row statistics exactly (40/25/20 m: +146.5 / +210.6 / +268.7).
- KRT (full MOTA -6.3 / 10.1 / 20.7 at 40 / 25 / 20 m) vs: Dynablox +17.1 / +45.0 / +67.8 comparable (wins 7, 10, 14 /21);
  M-detector +144.6 / +207.1 / +264.8 SINS better (19/21 each); ST +17.8 / +45.9 / +67.0 comparable; EMMC +21.6 / +51.4 / +67.9
  comparable; DFM -39.9 / -39.9 / -42.8 SINS worse (1, 1, 2 /21). Same verdicts as with S2 at every range.

## 80. EXITCLASS A/B (v3 point 3, user OK 07/12) + missed persons by cause (B)
- chain_exitclass_ab.sh 07/12 22:10 - 08/12 01:59: CODa dev B0/XC x3 complete (54 runs, NAS sins_final/dev/exitclass/coda);
  XC rep 1 heirs 47 (> 0: no early stop). Lab: every run stopped at 1942 by run_sanity on 5 tf2_buffer "[ERROR] Do not call
  canTransform ... with a timeout" lines, which every paper-v2 lab final also has (5 per run): run_sanity.py now ignores that
  line (08/12); the 6 stopped runs are in bags/final_scratch/lab_xc_failed_sanity/ (pass the fixed check, not used). paper-v2
  restored, every node identical to the backup. Lab restart (user "riparti" 08/12): chain_exitclass_lab.sh, after freeing disk
  (user OK: 19 GB of old dev lab runs bags/lab_qualisys/runs -> NAS derived/lab_dev_runs_archive/runs, checksum-verified, then
  removed locally).
- B: eval/scripts/analysis/person_misses.py -> final_v2/analysis/person_misses_7dec.{json,md}: S2 CODa dev + unseen, 3 reps, e3
  merged; per FN Pedestrian row the stage where it is lost (checked from the output backwards). FN totals equal the e3 JSONs in
  all 54 runs. All 18 windows: FN 22.0% of 67152 person rows; causes: published as static 36%, swallowed / merged 28%,
  displaced 1-2.5 m 14%, no detection 11%, detected no track 6%, track not published 5%. In FOV: swallowed 45%, static 24%;
  out of FOV: static 41%, swallowed 21%. Dev: static 32%, displaced 21%; unseen: static 38%, swallowed 33% (3_w1, 2_w3 crowds).
- EXITCLASS CODa verdict (eval/scripts/analysis/exitclass_cmp.py -> eval/results/dev/exitclass/coda/exitclass_verdict.{json,log}):
  e3 XC vs B0 wins 19/27 (p 0.026) = ADOPT by the rule (at the threshold), pooled MOTA 58.4 -> 59.1 (+0.7), no seq veto (seq0
  58.6 -> 61.0, seq10 51.6 -> 53.3, seq16 63.4 -> 62.8). Testing frames 16/27 (no), e3ib 15/27 (no), pdprev 19/27 (+1.7), state
  19/27. FP 1327 -> 1217, FN 3746 -> 3756, IDSW 138 -> 149; F1 PD state 50.6 -> 49.5, pdprev 40.2 -> 43.5; F1 D 90.2 -> 90.4.
  Heirs: 108 over 27 runs (0 in w2, 16 max). Exit losses gap 0.5: landing on a static re-born track 24/49 (49%) -> 16/48 (33%).
  Latency identical (median 50, p90 max 126, 3 runs > 100 in both arms). 16_w1 dominates the variance (+70 / +296 / -269 err).
- EXITCLASS lab (chain_exitclass_lab.sh 08/12 10:06 - 12:34, sins 618e6da, tracker 1fe4abe9 as CODa): 36 runs, all sanity OK.
  Heirs 0 in all 18 XC runs (the switch never fires on the lab: no camera exits with a static re-born track there), so B0 and XC
  run the same logic and any difference is run noise. Pooled MOTA (6 seqs, mocap main) B0 97.2 / 96.7 / 95.0 (mean 96.3), XC
  95.3 / 95.4 / 97.1 (mean 95.9); per seq identical up to noise except 1950, bimodal in both arms (B0 97.3 / 95.5 / 87.7, XC
  86.7 / 88.1 / 97.8). No regression. -> eval/results/dev/exitclass/lab/lab_noreg.json. paper-v2 restored (220a266), every node
  identical to the backup. EXITCLASS complete: CODa ADOPT at the threshold, lab neutral; adoption into v3 is the laptop's call.

## 81. LATEUNIQUE A/B (V4, laptop request 08/12, user OK "Sì, lancia" in the lab session)
- sins v3-lateunique 13fb23d (618e6da lineage + dbscan_csr fast path default off + fusion_late_leaves_unique_track default off).
  Profiles coda_v3lu / lab_v3lu differ from the v2 profiles only by fusion_late_leaves_motion_comp + _unique_track (checked).
  B0 rerun (detector binary differs from EXITCLASS: md5 e839ca84; tracker 1fe4abe9 unchanged).
- chain_lateunique_ab.sh started 08/12 12:43: CODa dev B0/LU x3 alternated, early stop on 0 compensated leaves after LU rep 1,
  then lab x3, then paper-v2 restore with node check. NAS sins_final/dev/lateunique, results eval/results/dev/lateunique. ~6-7 h.
- Done 08/12 18:40 (CODa 54 + lab 36 runs, all sanity OK; LU rep 1 compensated 4899 > 0, no early stop). paper-v2 restored
  (220a266), every node identical to the backup. Verdict (eval/scripts/analysis/lateunique_cmp.py ->
  eval/results/dev/lateunique/lateunique_verdict.{json,log}): REJECT. e3 LU vs B0 wins 14/27 (p 0.50), pooled MOTA 58.6 -> 57.8
  (-0.9), seq16 VETO (64.6 -> 61.2; 16_w1 +249 / +210 / +186 err in all reps), seq10 +2.4, seq0 flat. Testing frames 11/27,
  pdprev 13/27 (-2.1). FP 1395 -> 1323, FN 3653 -> 3708, IDSW 136 -> 264 (x1.9); F1 PD state 53.3 -> 51.6, pdprev 44.0 -> 39.6,
  F1 D 90.3 -> 89.6. Late leaves (27 LU runs): compensated 16440, ambiguous 5405 (24.7% of the gated), class-only 3971.
  Missed persons (e3 merged, person_misses rules, FN check 0 mismatches): FN 17.3% -> 17.8%; swallowed 731 -> 724 (16.0% ->
  15.3% of FN), published as static 1397 -> 1548. Latency same (median 50 / 49, p90 max 127 / 150). Lab: pooled MOTA B0 95.3 /
  95.4 / 97.2 (96.0), LU 96.5 / 95.4 / 93.7 (95.2), 1950 bimodal in both arms (LU r3 80.4); lab compensated 5-445 per run.

## 82. V3 fast DBSCAN KITTI identity check + NAS backup (laptop request 9/12; run with user OK "Sì, lancia" in the lab session)
- Backup: jo_sim pulled (c99d39be); COORDINATION.md + report_page/sins_status.html + img/ (7) -> NAS claude_handoff/
  laptop_backup_9dec/ (md5 verified, 9 files; v/ not in git, skipped as asked).
- chain_fastdbscan_kitti.sh 09/12 12:11 - 13:46: sins v3-fastdbscan f4933ac (detector md5 101fbf49), profile kitti_v3dbv (sins/cfg,
  untracked) = kitti_tracking_v2 (no point budget) + dbscan_csr_threads 4 + dbscan_csr_verify true. 21 KITTI seqs x1 (+9 harness
  reruns on p90 flags, expected: verify runs both paths), sanity OK. paper-v2 restored (220a266), every node identical to backup.
- Result (eval/results/dev/fastdbscan/kitti_verify.{log,json}, last verify line per run): 0 mismatching calls out of 459364
  (20 selected runs) / 692237 (all 29 runs incl. reruns). Mean per call reference 0.51 ms vs fast 0.37 ms (x1.38 on this PC;
  per seq x1.2-1.5, 0020 0.94 -> 0.63). 0012 has no verify line: 78 scans < the 100-scan log period (not a failure).

## 83. RETROFUSION A/B (V6, laptop request 9/12; user OK "Sì, il controllo aspetta" in the lab session) - STOPPED
- chain_retrofusion_ab.sh started 09/12 17:24 (sins e9290a5, detector md5 bf0896aa, tracker 1fe4abe9; coda_v3rf / lab_v3rf = v2 +
  fusion_retro_leaves only, checked) while another user's FIDO job (run_fido.py, 8 workers, foreign CPU ~1255%, load1 14-22) ran.
- The load gate waited the full 2 h per run, then ran "loaded": B0 w1 r1 latency median 153 / p90 551 ms, drops 7%; B0 w2 r1
  failed sanity (YOLO 203-205 messages for 450 scans: starved), which ended B0 rep 1. Stopped by the lab session 21:34 (own
  processes only; FIDO untouched); paper-v2 rebuilt (220a266), every node identical to the backup.
- No valid run. Partial outputs kept, not used: NAS sins_final/dev/retrofusion/coda/B0/w1_r1, bags/final_scratch/coda/B0_v2_coda0_w2*.
  To be relaunched from scratch (same script) when the PC is free, with a new user OK.

## 84. D8 LV-DOT CODa rerun, faithful input: lab setup + pilot 2_w3 (laptop request 11/12; user OK "Ok" in the lab session)
- Setup:
  - git pulled to 72e5cd12, which contains 0ea69261;
  - lvdot-noetic:upstream loaded from the NAS docker_images tar (md5 dbc0c301 OK, 10.1 GB);
  - new venv ~/.venvs/lvdot_d8 (rosbags 0.11.7, numpy 2.5.2, PyYAML 6.0.3, opencv-python-headless 5.1.0), because sins_eval has no cv2.
- Lab copies (paths only, the Dell files untouched):
  - eval/baselines/safe_rm_lab.sh (refuses /mnt/nas-imperatore; local root bags/final_scratch/lvdot_d8);
  - eval/baselines/lvdot/run_lvdot_coda_{d8,v3}_lab.sh;
  - scratch bags/final_scratch/lvdot_d8, with coda -> NAS coda_windows (read only).
- NAS lvdot/coda_v3/crashes.log already holds 2 lines from 15:36 (d8F1_coda2_w3 rc=127, the Dell's attempt that never started).
- Pilot: run_lvdot_coda_d8_lab.sh coda2_w3 pilotF1_coda2_w3, local only (bags/final_scratch/lvdot_d8/lvdot_out, not archived).
  1. Odom z zeroed: 385 messages, before min 14.90 / max 15.58 m, now all 0.
  2. YOLO receives images:
     - the launch remaps the YOLO node's hard-coded /camera/color/image_raw to /front_camera/...;
     - detector.log prints "Color image topic: /front_camera/camera/color/image_raw" (coda_v2: /camera/color/image_raw);
     - the YOLO node logs to ~/.ros (output="log"), so detector.log has no per-image line. The only YOLO trace there is upstream's
       vis_callback cv_bridge KeyError 16, which kills only the debug-image timer and is present in the coda_v2 log too. It is
       raised only after an image was received and detected (img_detected), so it proves YOLO got images.
  3. Tracked boxes per frame:
     - tracked_bboxes: mean 18.2 (max 43), 570/574 messages non-empty;
     - dynamic_bboxes: mean 2.9, 483/574 non-empty;
     - old coda_v2 lvdotF1_coda2_w3: 0 in all 1167 messages.
- Caveat: the run was loaded (foreign load1 about 19-20 of 20 cores).
  - The output rate was 574 messages over the 38.5 s window (about 15 Hz), against 1167 (about 30 Hz) in coda_v2.
  - LV-DOT's 0.033 s timers lose half the cycles under this load, so the 45 runs should wait for a quiet PC (or the user decides).

## 85. D8 LV-DOT CODa rerun: 45 runs done (user chose "Lancia subito" despite the load)
- run_lvdot_coda_v3_lab.sh ran 16:26-17:28 on 11/12. 45/45 runs passed on the first try (no crash, no "process has died").
- Each bag is archived on NAS derived/baselines_ext/lvdot/coda_v3/lvdotF<rep>_<window>.bag. MD5SUMS.txt has 45 lines; logs are in logs/<name>/.
- crashes.log still holds only the Dell's 2 lines from 15:36.
- Every run records /yolo_detector/detected_bounding_boxes as well (commit 697f62e0).
  - 2_w3 r1: YOLO non-empty in 52/1114 messages (0.07 persons per message). Tracked boxes 17.2 per message, dynamic 2.7.
  - 2_w1: YOLO 0 persons (the GT has no pedestrian in_fov).
  - YOLO person recall is therefore low but non-zero. This is upstream inference: a 352x352 stretch, no letterbox, yolo11n.
- Caveat to declare: the runs were made under foreign load (load1 about 18-20 of 20 cores). The pilot's output rate was about 15 Hz,
  against about 30 Hz in coda_v2.
- Scoring (e3 / pdprev / state / state_raw as eval_final) is not done here; it is left to the laptop.
- Local scratch bags/final_scratch/lvdot_d8 is kept (the d8F* bags and the pilot). powerprofile is back to balanced.

## 86. VB (one box per vehicle) running, VM (vehicle memory) queued (laptop requests 14/12; user OKs also typed in the lab session)
- VB: chain_vehbox_lab.sh started 14/12 17:59.
  - VEHBOX START at 18:00:21: sins fa7e229, detector md5 e10c9694f333, tracker md5 1fe4abe98a75.
  - First item: SANITY OK G0_v2_coda0_w1.
  - coda10_w1_stereo_tc was staged from the NAS (rsync, no [TBD] fallback).
  - By 19:18, 19 runs had SANITY OK and 0 had failed; the chain was in arm AP r1.
  - Foreign load was low at the start (load1 about 1.3).
- VM: chain_vehmem_lab.sh queued at 19:18. It runs from a copy in bags/final_scratch/logs, identical to origin/sins, because the repo is
  not pulled during a chain. It waits for vehbox.done, then builds fe97a8b.
- VB incident (found 19:19): G0 rep 1 stopped after w1.
  - Cause: stale bags/coda/runs/G0_v2_coda<w>.done markers from 18/11, left by a run that crashed before cleanup. run_coda skipped
    the run, then make_manifest failed on the missing bag and exited that run_final call.
  - The same collision existed for G0r2/G0r3/SA/SAr2/SAr3 (53 markers in all). They and their _logs were moved, not deleted, to
    bags/final_scratch/stale_done_18nov at 19:19, before SA r1 started. SA r1 w1 then ran normally (SANITY OK).
  - G0 r1 completion (8 windows w2..16_w1, same binary and profile) is queued after VM:
    eval/scripts/final/chain_vehbox_g0r1_fix.sh (log vbfix.log). It waits for vehmem.done, checks the md5 equals the VB runs, and
    restores paper-v2. User OK typed in the lab session.

## 87. VB + VM done, scored (rq_cmp, e3 sign test 19/27 + per-seq veto)
- VB: chain_vehbox_lab.sh ran 14/12 17:59 to 15/12 00:33 (101 SANITY OK, 0 fail; one G0 w1 r1 rerun for 1.33% drops). The G0 r1
  fix-up ran 04:07-04:37 (8 SANITY OK, md5 = VB). paper-v2 was restored after each chain; nodes identical to the backup.
- VM: chain_vehmem_lab.sh ran 00:35-04:05.
  - fe97a8b built, tracker md5 183f694edfe9.
  - Smoke counters: "vehicle memory: 259 pieces merged into a remembered vehicle, 8 duplicate".
  - 54 SANITY OK, 0 fail.
- Verdicts. e3 wins/27 and pooled MOTA are against G0 (coda_v4slg). The sign-test threshold is 19/27.

| arm | e3 wins/27 | pooled MOTA | veto | verdict |
|---|---|---|---|---|
| FM | 2 | 61.5 -> 50.1 | all seqs | rejected |
| AP | 10 | 61.5 -> 61.5 | none | rejected |
| SA | 14 | 61.5 -> 60.6 | seq10 | rejected |
| VM | 13 | 61.4 -> 59.1 | seq0, seq10 | rejected |

  - FM: FN up about 1500 per rep.
- Per-rep pooled FP / FN / IDSW and the IDSW on 10_w4 and 10_w1 are in eval/results/dev/{vehbox,vehmem}/counts.txt.
  - VM lowers IDSW on 10_w4 (17/15/25 against G0's 35/19/37), but not on 10_w1 (16/17/15 against 19/13/13).
  - VM's pooled IDSW is not lower: 137/115/131 against 143/115/138.
- Files: eval/results/dev/vehbox/rq_cmp_vb.txt and eval/results/dev/vehmem/rq_cmp_vm.txt; counts script
  eval/scripts/analysis/vb_vm_counts.py.

## 88. VM2 done, scored (vehicle memory 2nd round, sins c9bc2c7)
- chain_vehmem2_lab.sh ran 15/12 09:51-13:24. Tracker md5 5e382308890b. Smoke 10_w1+10_w4 passed (section 86 counters), then
  G0 vs VM x3 on CODa dev: 54 SANITY OK, 0 fail, 0 reruns. paper-v2 220a266 restored; nodes identical to the backup.
- Decision rule (rq_cmp G0 VM): e3 14/27 wins (L 13), p 0.50, so **not adopted**. Pooled MOTA 59.8 -> 62.0 (+2.2), with no seq veto
  on e3 (seq0 63.3->63.7, seq10 53.4->57.4, seq16 63.5->64.9). pdprev has a seq0 VETO (49.7->46.5). e3/test 16/27, +3.0.
- Pooled per rep (counts.txt):

| arm | FP | FN | IDSW | MOTA | IDSW 10_w4 | IDSW 10_w1 |
|---|---|---|---|---|---|---|
| G0 | 1296/1096/1206 | 3520/3662/3931 | 144/142/123 | 60.4/60.9/58.0 | 48/22/40 | 13/13/16 |
| VM | 1012/914/1071 | 3584/3646/3676 | 127/119/130 | 62.3/62.7/61.1 | 22/14/19 | 27/25/7 |

- The VM gain comes from fewer FP (about -200 per rep). FN is about the same and IDSW is a little lower. The window results vary a lot
  between reps (for example 10_w3 +117/-104/-140 and 16_w1 +15/+39/-320), so the sign test does not pass.
- vm_diag (an unmodified copy with the paths set to vehmem2; the repo script was not changed):
  - Rows G0 matched and VM lost on 10_w1: 34.7 per rep, against 179.7 in VM round 1.
  - Lost rows rose on 16_w1 (100.7 against 32.0): 64 pedestrians and 31 riders.
  - Swallowed by a VM box over 3 m: 12% (19% before). No VM box within 3 m: 40% (61% before).
- Latency p90: median 90 ms for G0 and 98 ms for VM. Only w1 is over 100 ms: G0 101/126/124, VM 126/154/175 (load1 1.2-1.8).
  Max drop 1.17%.
- Files: eval/results/dev/vehmem2/{rq_cmp_vm2.txt,counts.txt,counts.json,vm_diag.log,vm_diag_lost.csv,vm_diag_fp.csv,coda/}.

## 89. VM2 gaps (gap_vm2.py) + VM2b queued (3 more reps, user OK in the lab session)
- User (lab session, 15/12): "Assicuriamoci che non sia fortuna e cerchiamo di capire con questa versione quali lacune rimangono".
  AskUserQuestion answer: "Altre 3 ripetizioni dev". The unseen windows 2/3/18 were not used, so the test set stays clean.
- Why the rule is kept: the G0 of the VM2 chain is low (59.8) against the G0 of the VB and VM chains (61.5, 61.4). That is the
  same binary and profile, so most of the +2.2 may be G0 noise.
- eval/scripts/analysis/gap_vm2.py (new, analysis only): e3 merged 1 m, all 54 vehmem2 runs. Totals match counts.txt.
  Outputs: eval/results/dev/vehmem2/gaps/.
- VM2 errors, mean per rep: FN 3635, FP 999, IDSW 125 (G0: 3704 / 1199 / 136). FN dominate.
  - FN by stage: displaced 1-2.5 m 1100, published as static 965, swallowed/merged 669, no detection 460, detected but no
    track 310, track not published 133.
  - FN by who:
    - Riders in FOV, GT not moving: 1643, nearly all on 16_w1 (parked bikes and scooters). 16_w1 alone has 2026 FN, 56%.
    - Pedestrians out of FOV, moving: 1045 (LiDAR only).
    - Pedestrians in FOV: 511. Vehicles: 339.
  - VM2 adds about 83 swallowed/merged FN (585 -> 669), and lowers published-as-static by about 109 (1074 -> 965).
  - FP: clutter with no GT within 2.5 m is 728 (G0 888), mostly boxes under 3 m. Displaced is 258, the other half of the displaced
    FN. Near-GT duplicates fall from 53 to 13.
  - IDSW: vehicle swaps fall from 16.3 to 3.7. The rest are pedestrians re-acquired after a loss (38) and riders replaced (24).
- VM2b: eval/scripts/final/chain_vehmem2b_lab.sh runs G0 and VM reps 4-6 in the same NAS folder (_r4.._r6), same binary
  (md5 check 5e382308890b), order G0 4, VM 4, VM 5, G0 5, G0 6, VM 6, about 3.5 h. Then paper-v2 is restored.
  Log: bags/final_scratch/logs/vehmem2b.log.
- 15/12 15:15: VM r5 10_w4 failed run_sanity. YOLO gave 140/134 messages for 369 scans, with foreign CPU load at 146% in load.txt.
  run_final then stopped, so VM r5 10_w5 and 16_w1 were not run. The chain went on with G0 r5, G0 r6 and VM r6.
- Fix-up queued with the user's OK in the lab session ("Sì, in coda"): eval/scripts/final/chain_vehmem2b_fix_lab.sh, log
  vehmem2bfix.log. It waits for vehmem2b.done and moves the failed run, not deleted, to bags/final_scratch/vm2b_failed_sanity/. It
  rebuilds c9bc2c7, checks md5 5e382308890b, reruns VM r5 10_w4, 10_w5 and 16_w1, and restores paper-v2.

## 90. VM2b done: VM2's gain was luck (rule on 5 reps)
- VM2b ran 13:47-16:46 and the VM r5 fix-up 16:48-17:01 (3 SANITY OK). paper-v2 was restored after each; nodes identical to the backup.
- **G0 r5 is missing.** At 15:28 the staging of coda0_w1 from the NAS failed ("[TBD] convert", no local input). make_manifest
  then raised FileNotFoundError on bags/final_scratch/coda/coda0_w1/metadata.yaml and run_final exited, so no G0 r5 window ran.
  The empty run is left in bags/final_scratch/coda/G0r5_v2_coda0_w1. No fix-up was run (see below).
- VM now has 6 complete reps and G0 has 5 (r1-r4, r6). The rule was applied on the 45 pairs (reps 1 2 3 4 6).
  rq_cmp.py now takes REPS="..."; the default stays 1 2 3 with identical output. With other reps the threshold is the same
  p as 19/27 (0.026).
  - e3: **19/45 wins (L 26), p 0.88**. Pooled MOTA G0 61.1, VM 60.9 (-0.1). seq0 64.2->62.2, seq10 55.8->54.8, seq16 64.1->65.1.
    pdprev has a seq0 VETO. All views: no.
  - Pooled MOTA per rep (counts_6reps.txt):
    - VM: 62.3 62.7 61.1 | 59.5 60.6 59.2.
    - G0: 60.4 60.9 58.0 | 62.4 63.6.
    - The +2.2 of reps 1-3 reverses in reps 4-6. On these windows the spread between reps of the same arm (about 3-5 MOTA
      points) is larger than the VM2 effect.
  - What does hold on all reps: vehicle IDSW on 10_w4 is lower (VM 14-26, G0 19-48). Pooled IDSW: VM 118-133, G0 115-147.
- G0 r5 would add 9 pairs. Even if VM won all 9, it would reach 28/54, still far from significance, so it was not rerun.
- Verdict: **VM2 not adopted**. Any gain is below the rep-to-rep noise. Outputs:
  eval/results/dev/vehmem2/{rq_cmp_vm2_5reps.txt,counts_6reps.txt}.

## 91. Why VM2 does not improve (gap_vm2.py on all reps: G0 5, VM 6)
- User question (lab session): why does this version not improve the result? gap_vm2.py now takes REPS and GAPOUT (default
  unchanged). Outputs: eval/results/dev/vehmem2/gaps6/. Means per rep below; G0 first, then VM.
1. The target is small. Vehicles are a small share of all errors, about 4890 per rep:
   - vehicle FN: 328 / 351;
   - vehicle IDSW: 39 / 32.
   Perfect vehicle handling would gain at most about 3 MOTA points. Most errors are elsewhere:
   - riders in FOV not moving (parked bikes and scooters, almost all on 16_w1): 1709 / 1643;
   - pedestrians out of FOV, moving: 1009 / 1046;
   - boxes displaced 1-2.5 m: about 1110 FN plus about 270 FP.
2. Where it acts, VM2 does what it should:
   - vehicle swaps: 15.2 -> 3.8;
   - duplicates within 1 m of a GT: 49 -> 15;
   - published as static: 1020 -> 959;
   - IDSW on 10_w4: 34.8 -> 20.5.
3. It also has side effects of the same size, so the net is about 0 (total errors about 4886 / 4905):
   - swallowed/merged FN: 602 -> 665;
   - clutter FP with no GT within 2.5 m: 788 -> 839;
   - displaced FP: 255 -> 281;
   - moving-vehicle FN: 129 -> 144;
   - errors on 10_w1: 467 -> 506.
4. The noise is larger than the effect:
   - Total errors per rep: G0 4559-5260, VM 4679-5109. That is about 2 MOTA points std, against an effect of about 0.2.
   - The noisy windows: 10_w3 (G0 16-278 errors, all FP), 16_w1 (G0 2183-2485), 10_w4 (402-624).
   - With 3 reps, only an effect of several points can be told apart from noise.
- Next targets by size: parked bikes/scooters (16_w1), displaced boxes, and LiDAR-only pedestrians outside the camera FOV.
  Separately, the instability of 10_w3 and 16_w1 between identical runs inflates every A/B.

## 92. SM (still-object shape memory) done and scored: not adopted
- User OK typed in the lab session (15/12, AskUserQuestion "Sì, lancia"); it had also been given in the laptop session.
- chain_stillmem_lab.sh, sins 55969c0, tracker md5 a77e4e18b2e0: 15/12 23:41 to 16/12 03:16.
  - 55 SANITY OK, 0 fail. Reruns used: SM w1 r3, plus G0 w1 r4 from vehmem2.
  - paper-v2 restored; nodes identical to the backup.
  - Before the first run, 54 stale .done + _logs (SM_, SMr2_, SMr3_ from 17/11) were moved to
    bags/final_scratch/stale_done_sm_1512. Not deleted.
- Smoke counters (still memory):
  - 10_w3: 3663 boxes given the shape, 287 pieces absorbed, 13 releases (229 moved ticks), 0 dropped, 702 left to a mover,
    447 ms total.
  - 10_w4: 3256 boxes given the shape, 149 pieces absorbed, 22 releases (361 moved ticks), 0 dropped, 734 left to a mover,
    513 ms total.
- Pairing, by order: SM r1..r5 against G0 r1 r2 r3 r4 r6 of dev/vehmem2. A symlink tree in the scratchpad renames G0r6 to r5;
  rq_cmp REPS="1 2 3 4 5".
  - e3: **21/45 (L 24), p 0.72, no**. Pooled MOTA G0 61.1, SM 61.3 (+0.2).
    seq0 64.2->60.2, seq10 55.8->57.0, seq16 64.1->64.6. No e3 VETO: seq0 is not below the min of G0.
  - pdprev: seq0 VETO (50.1->41.3); e3ib 21/45 -0.3; state 20/45 +0.3.
  - All views: no.
- Pooled per rep:
  - SM MOTA 61.6 61.5 61.7 60.1 61.3; G0 60.4 60.9 58.0 62.4 63.6.
  - Fresh G0 r7: 61.0, FP 1059, FN 3646, IDSW 177. It is inside the G0 spread (58.0-63.6).
  - SM: FP 958-1118, FN 3642-3691, IDSW 105-186.
- Gaps (gap_vm2.py with GAPN/GAPARMS, eval/results/dev/stillmem/gaps/sm_vs_g0.log). Means per rep, G0 then SM.
  - Totals: FN 3661 / 3684, FP 1093 / 1022, IDSW 133 / 145.
  - 10_w3 (truck): FP 108 -> 66, all "no GT within 2.5 m". The mechanism removes truck clutter, but e3 ignores that truck,
    so this is FP only.
  - 16_w1 (bike rack): rider FN published as static 349 -> 285, but swallowed 281 -> 308 and displaced 564 -> 574.
    Window FN 2091 -> 2059 (-1.5%). IDSW 43 -> 48.
  - seq0: w1 FN 278 -> 306 and IDSW 20 -> 33; w2 FP 50 -> 72. This is the seq0 loss.
  - Moving-vehicle FN out of FOV: 95 -> 117. Rider IDSW: replaced 20 -> 29, reacquired 19 -> 25.
- Lab latency p90, median per window: equal except 10_w5 (76 -> 99 ms) and 16_w1 (51 -> 71 ms). w1 reaches 175 ms in both arms.
  Files: eval/results/dev/stillmem/{rq_cmp_sm.txt,counts.txt,latency.txt,gaps/}.

## 93. SM2 (still memory round 2, sins 2ec9440) done and scored: not adopted, the seq 0 loss is still there
- Approval: user OK typed in the lab session (16/12, AskUserQuestion "Sì, lancia"), on top of the laptop-session OK.
- Run: chain_stillmem2_lab.sh, tracker md5 782809f4bbe4, 08:41-11:37. All 45 runs passed SANITY, 0 fail, no reruns used. paper-v2
  was restored and its nodes match the backup. No stale S2 markers were present.
- Smoke counters (still memory):
  - 10_w3: 8301 shapes / 1003 absorbed / 67 releases / 1609 left to a mover / 1164 ms.
  - 10_w4: 8827 / 483 / 94 / 1472 / 1433 ms.
  - About 2-3x SM on every counter.
- Rule: S2 r1..r5 against G0 r1 r2 r3 r4 r6 of dev/vehmem2, pairing as in SM. rq_cmp REPS="1 2 3 4 5".
  - e3: **19/45 (L 26), p 0.88, no**. Pooled MOTA G0 61.1, S2 61.2 (+0.1).
  - Per seq: seq0 64.2->59.9 (no e3 VETO), seq10 55.8->57.3, seq16 64.1->64.4.
  - pdprev: seq0 VETO (50.1->42.0), and also VETO in pdprev/test (48.5->39.2).
  - No view passes.
- Pooled per rep:
  - MOTA 62.4 / 61.8 / 62.0 / 58.5 / 61.2.
  - FP 940-1303, FN 3626-3725, IDSW 119-172.
- Gaps (eval/results/dev/stillmem2/gaps/s2_vs_g0.log). Mean per rep, G0 / SM / S2:
  - Totals: FN 3661 / 3684 / 3661; FP 1093 / 1022 / 1053; IDSW 133 / 145 / 150.
  - 10_w3: FP 108 / 66 / 67, all clutter (truck). FN unchanged at 4.
  - 16_w1:
    - FN 2091 / 2059 / 2045.
    - Riders in FOV published as static: 340 / 274 / 281.
    - Riders swallowed: 281 / 308 / 323.
    - IDSW 43 / 48 / 60, mostly riders replaced: 5.4 / 6.8 / 18.4.
  - w1 riders (the seq 0 loss):
    - Riders in FOV "detected, no track" 18.8 / 48.8 / 44.2: the rider is detected but no track is within 1 m.
    - Rider IDSW replaced 14.8 / 22.2 / 25.2.
    - So the 2ec9440 fix (out-of-FOV parked bikes) does not touch the w1 loss: it is in FOV and the same in SM and S2.
  - 10_w4 IDSW 34.8 / 31.2 / 22.0.
- Lab latency p90, median per window, unchanged except 10_w5 76->96 ms. w1 median is 106 (G0 126). Max p90 175 ms. Max drop
  1.17%.
- Files: eval/results/dev/stillmem2/{rq_cmp_s2.txt,counts.txt,latency.txt,gaps/}.

## 94. SM3 (still memory round 3, sins f38910f) done and scored: w1 rider loss fixed, gain still noise; not adopted by the rule
- Approval: user OK typed in the lab session (16/12, AskUserQuestion "Sì, lancia").
- Run: chain_stillmem3_lab.sh, tracker md5 31c957ab1d56, 13:13-16:25.
  - 48 SANITY OK, 0 fail. Reruns used: w1 r2, r3, r5 (selected.json, drop > 1%).
  - paper-v2 restored (220a266); nodes differing from the backup: none.
- Smoke counters:
  - 10_w3: 1572 remembered-shape boxes / 609 absorbed / 4 releases / 661 left to a mover / 392 ms.
  - 10_w4: 234 / 18 / 1 / 116 / 155 ms.
  - About 5x fewer shapes than S2.
- Rule: S3 r1..r5 against G0 r1 r2 r3 r4 r6, same pairing as SM and S2 (eval/results/dev/stillmem3/rq_cmp_s3.txt).
  - e3: **22/45 (L 20), p 0.62, no**. Pooled MOTA G0 61.1, S3 61.6 (+0.6).
  - Per seq: seq0 64.2->62.3, seq10 55.8->56.7, seq16 64.1->65.0.
  - **No VETO in any view.** pdprev seq0 50.1->48.8 (S2 42.0); pdprev/test seq0 48.5->46.8.
  - No view passes 28/45: e3/test 18, e3ib 21, pdprev 19, state 22.
- Pooled per rep:
  - MOTA 60.4 / 62.3 / 62.1 / 61.7 / 61.6.
  - FP 986-1180, FN 3550-3666, IDSW 105-175.
- Gaps (gaps/s3_vs_g0.log). Mean per rep, G0 / SM / S2 / S3:
  - Totals: FN 3661 / 3684 / 3661 / **3596**; FP 1093 / 1022 / 1053 / 1065; IDSW 133 / 145 / 150 / 133.
  - w1 riders in FOV "detected, no track" 18.8 / 48.8 / 44.2 / **18.8**.
    - Rider IDSW replaced 14.8 / 22.2 / 25.2 / 12.8.
    - w1 FN 278 / 306 / 304 / 278.
    - The size limit removes the seq 0 side effect.
  - 16_w1:
    - Riders in FOV published as static 340 / 274 / 281 / 273: the gain is kept.
    - Riders swallowed 281 / 308 / 323 / 325: the side effect is still there.
    - Rider IDSW replaced 5.4 / 6.8 / 18.4 / 4.2.
  - 10_w3 clutter FP 107 / 66 / 67 / **95**: most of the truck gain is lost (small pieces no longer absorbed).
  - 10_w4 FP 152 / 149 / 139 / 177.
- Lab latency p90, median per window: unchanged except w1 126->129 and 10_w5 76->96 (as S2), 10_w3 90->100.
  - Max p90 176 ms (w1 r1; G0 also has 176).
  - Max drop 1.33%.
- Reading: S3 is the best still-memory variant (no veto, FN -65, IDSW as G0), but +0.6 MOTA is within the ~2-point rep
  noise and the sign test is 22/45. Not adopted under the frozen rule.
- Files: eval/results/dev/stillmem3/{rq_cmp_s3.txt,counts.txt,latency.txt,gaps/}.

## 95. S3DBG: one diagnostic run of CODa 16_w1 with the tracker per-track CSV (measurement, not an A/B)
- Request: LOQ session, 16/12 evening. Why: swallow_diag.py (d823a4a1) shows ~140 rows/rep of 16_w1 rack riders that have their own fused
  detection but no published track of their own. The CSV should tell whether the cause is the duplicate check
  (track_duplicate_dist_thresh 0.5 m / IoU 0.3) or association theft.
- Approval: user OK typed in the lab session (AskUserQuestion "Sì, lancia"), on top of the LOQ-session OK.
- Run: chain_s3dbg_lab.sh, 20:51-20:58, sins f38910f, tracker md5 31c957ab1d56 (same as the S3 runs), STEREO=1 STEREO_TC=1.
  - Profile: throwaway copy coda_v6smldbg = coda_v6sml + track_debug_csv. coda_v6sml is untouched; the copy was moved to
    bags/final_scratch/cfg_coda_v6smldbg_1612.
  - SANITY OK. Drops 0%, latency p90 51 ms.
  - The bag keeps /sins/tracker/tracks and /sins/dbscan_detector/fused/detections3d.
  - paper-v2 restored (220a266); nodes differing from the backup: none.
- Output:
  - Run: NAS derived/sins_final/dev/stillmem3/coda/S3dbg/16_w1_r1/.
  - CSV: S3dbg/16_w1_r1_tracks.csv, 156119 lines, verified with cmp. The local copy is bags/coda/runs/dbg_S3dbg_16_w1.csv.
- The analysis is done on the LOQ.

## 96. RS (rack split, sins a7ea8dd, coda_v7rs) done and scored: pdprev seq0 VETO, swallowed riders unchanged; not adopted
- Approval: user OK typed in the lab session, 17/12 (AskUserQuestion "Sì, lancia"), on top of the LOQ-session OK.
- Run: chain_racksplit_lab.sh, 01:03-04:00.
  - Build: tracker md5 31c957ab1d56 (as S3), detector md5 4eabc200e17e.
  - 45 SANITY OK, 0 fail, no reruns used.
  - paper-v2 restored (220a266); nodes differing from the backup: none.
  - Profile check: coda_v7rs differs from coda_v4slg only by rack_split_min_width 0.9 in dbscan_detector.yaml.
- Smoke 16_w1 r1: "rack split: 17 of 400 rack-class objects cut into 36 parts".
  - The last print per rep on 16_w1 (r1-r5): 17/400->36, 18/400->38, 17/200->36, 17/300->36, 19/400->40.
  - So about 17-19 objects are cut per window.
- Rule: R r1..r5 against G0 r1 r2 r3 r4 r6 (rq_cmp_r.txt).
  - e3: **24/45 (L 21), p 0.38, no**.
    - Pooled MOTA G0 61.1, R 61.9 (+0.8).
    - Median per-rep MOTA G0 60.9, R 62.1.
    - Per seq: seq0 64.2->61.6, seq10 55.8->57.7, seq16 64.1->65.1.
  - **pdprev seq0 VETO** (50.1->44.3), and also in pdprev/test (48.5->42.7). No other veto.
  - No view passes: e3/test 21, e3ib 23, state 24.
- Per rep:
  - MOTA 62.1 / 61.1 / 61.6 / 62.6 / 62.1.
  - FP 935-1091, FN 3548-3667, IDSW 140-174.
- Gaps (gaps/r_vs_g0.log). Mean per rep, G0 / S3 / R:
  - Totals: FN 3661 / 3596 / 3618; FP 1093 / 1065 / 1001; IDSW 133 / 133 / 153.
  - 16_w1 riders in FOV:
    - Swallowed: 281 / 325 / 303.
    - Published as static: 340 / 273 / 271.
    - Detected, no track: 145 / 122 / 116.
  - 16_w1 swallowed riders per rep:
    - G0: 324 / 317 / 144 / 309 / 312.
    - R: 290 / 313 / 300 / 312 / 298.
    - So the rack split does not change the swallow.
  - 16_w1 IDSW 43 / 42 / **69**: rider swaps 1.8->11.0, rider replaced 5.4->15.6. The cut parts trade identities.
  - 10_w3 clutter FP 108 / 96 / **18**: the big drop is on the 10_w3 truck, not on the rack. Worth a look: the truck
    seems to be a rack-class object for the cut.
  - w1 riders: unchanged (detected, no track 18.8 / 18.8 / 19.6).
- swallow_diag.py (swallow/swallow.log), 16_w1, G0 vs R:
  - 'own' detection: 132 / 136 / 30 / 130 / 128 vs 127 / 136 / 136 / 133 / 135. Unchanged: the rider still has its own
    detection but no own track.
  - 'shared' detection: about 180 vs about 170. Slightly fewer merged at the detector.
  - Swallower box length 1-2 m: about 135 vs about 115. Slightly fewer.
- Lab latency p90, median per window: unchanged (16_w1 51 / 51) except w1 126->154 (max 177; G0 max 176) and 10_w3
  90->100. Max drop 1.17%.
- Files: eval/results/dev/racksplit/{rq_cmp_r.txt,counts.txt,latency.txt,rack_split_counter_16w1.txt,gaps/,swallow/}.

## 97. What the "displaced 1-2.5 m" FN really are (G0, user question 17/12, analysis only)
- User: the displaced-centre effect is not visible in the BEV videos. eval/scripts/analysis/gap_displaced.py re-splits the gap_vm2 cause on G0
  (vehmem2 reps 1 2 3 4 6, 45 runs) -> eval/results/dev/racksplit/gaps/displaced_split_g0.{log,csv.gz}.
- Of 1108.2 displaced FN per rep: 994.4 have the nearest 1-2.5 m box MATCHED to another GT (the agent has no box of its own, it sits next to a
  correctly tracked neighbour); only 113.8 have an unmatched box nearby (true offset; vehicles 69, pedestrians 38). Consistent with only 255 displaced FP.
- Neighbour-box FN: parked riders 673 (16_w1 rack 729 of all classes, w1 129), pedestrians 306 (moving 235, groups in 10_w2 / 16_w1).
- The label "displaced" was misleading; it is a crowd/adjacency miss. User 17/12: rack bikes are a pathological case (geometric split not
  realistic), out of scope. ForeLab recorded 15/12 (forelab/20261215, 2 seqs + mocap + video), to be processed.
- Artifact "SINS Sviluppi" v2 updated (bars split, rack out of scope, ForeLab card).

## 98. Consolidated analysis of SINS and its limits (user request 17/12: 4 independent analyses compared)
- eval/ANALYSIS_SINS_17dec.md (punk + LOQ eval/ANALYSIS_LOQ_17dec.md + subagents A, B; read-only, no runs).
- Stage-first FN split (agent A, eval/scripts/analysis/fn_stage.py -> eval/results/dev/analysis_17dec/fn_stage_g0.csv.gz):
  nothing 1438, own static track 1230, detection only 539, D/PD track 453 per rep (outside 16_w1: 512 / 544 / 248 / 265).
- Corrects s.97: "displaced" FN are not explained by adjacency; 394 of 1108 have their own static track within 0.5 m.
- Verdicts: pdprev seq 0 vetoes are real (SM/S2/RS FN above every G0 rep); XC is NOT in G0 (LOQ list wrong);
  the dominant fixable limit is still agents without a class (544 FN outside the rack).
- Artifact "SINS Sviluppi" v3: new sections 4 (how it works), 5 (limits in MOTA points), 6 (comparison).

## 99. Follow-up analyses of s.98 (user OK 17/12, analysis only)
- eval/ANALYSIS_SINS_17dec.md section 5; outputs eval/results/dev/analysis_17dec/ (rows_g0, fps_g0, fp_clutter_kind_g0, aa_rule.log, 10_w2 frames).
- Still unclassified agents: YOLO never labels them (97% fused det without class), not class decay. 10_w2 = seated people behind planters.
- Out-of-FOV onset delay ~125 FN/rep (~1 pt); walking out of FOV while tracked only 7% missed.
- Dev MOTA without rack bikes 67.1 (e3ib 69.2); without 16_w1 57.9.
- A/A: false adopt 0.5%, but >= 1 veto in 40% of identical draws; pdprev seq 0 veto alone 3%.
- Clutter FP: 10_w3 delivery truck IS annotated (our ignore disc, e3ib fixes it); ~220 FP our eval artefact, ~120 probable GT omissions, ~450 ours.

## 100. Audit of every claim in the 17/12 analysis and artifact (user: never from memory)
- All numbers re-checked against files; corrections listed in eval/ANALYSIS_SINS_17dec.md section 6 (rule 30/45, V7b/c/d 9-14/27,
  rack spacing median 0.65 m, low-point FN 278, two hypotheses marked not verified). Artifact "SINS Sviluppi" v6.
- Memory rule saved: verify every claim in data/code before writing it.

## 101. ForeLab phase 2: approved here, then moved to the LOQ (17/12)
- User OK typed in this session ("Sì, tutto") for ForeLab phase 2 on punk; shortly after, the user (LOQ session) moved all accuracy
  evaluations to the LOQ; punk keeps SINS development. Only prep was done here, nothing run (COORDINATION row FL2):
  paper-v2 binaries verified identical to bin_backup_paper_v2; reduced copy of the moving bag stopped at 2.1 GB (bags/forelab/, partial).
- Input notes for the LOQ: lab profile needs depth/color/points (May adapter from raw depth); ForeLab depth is compressedDepth only;
  the robot mcap has no message index.

## 102. D-state lapses of G0 (user 18/12: analysis first, then a proposed A/B; no runs)
- eval/scripts/analysis/dlapse_g0.py -> eval/results/dev/analysis_17dec/dlapse_g0.{csv.gz,log}. G0 5 reps (vehmem2 1 2 3 4 6), e3 merged 1 m.
- Moving GT rows missed within 1 s after a tick matched to a published DYNAMIC track P: 715.6/rep. What P is at the missed tick:
  gap_returns 293 (P unmatched this tick, back within 2 s; 170 with no fused detection within 1 m, of which 123 last 0.1-0.3 s;
  92 with a detection AND another track within 1 m), pub_far 154 (P published > 1 m away; 10_w4 119), lost 132,
  int_other 92 (P dynamic/PD on /sins/tracker/tracks but not in the scored output; 10_w1 38: cause NOT verified),
  int_static 44 (true D -> static lapse). Pedestrians 632 of 716.
- Code (sins 220a266 tracker_node.cpp publish(), l.3585-3612): unmatched tracks are never published unless
  track_publish_coasting_ticks > 0 (0 in G0); the switch and track_publish_coasting_established already exist.
- Reading: "keep D through short motion lapses" can reach only ~44 FN/rep (~0.35 pt); coasting publication over 1-3 tick
  detection gaps at most ~123-170 (~1-1.4 pt, before any FP cost). Both below the ~2-pt rep noise.

## 103. The 154 "pub_far" and 92 "int_other" of s.102 explained (user 18/12, analysis only)
- dlapse_g0.py extended (-> analysis_17dec/dlapse2_g0.{csv.gz,log}). Lab network down 18/12 night: NAS readable, nothing was running on punk.
- int_other 92/rep: the agent's own track is ON the agent (pre-filter distance median 0.32 m) and published, but the EVALUATION drops it:
  63.6 inside the 1 m ignore disc of an ignored GT object (a scored agent next to an ignored one loses its correct prediction),
  28.8 by the range gate (the prediction's robot distance falls outside range/min_range while the GT row is scored).
  Evaluation artefact (coda_eval.filter_pred drops predictions before matching), ~0.7 MOTA pt; same rule for every method.
- "pub_far" was misnamed: 135.6 of 154.2 are the agent's track P still published at median 0.43 m but MATCHED TO ANOTHER AGENT
  (the neighbour). 10_w4 GT 16 + 18 = two pedestrians walking side by side 0.67-0.91 m apart (mean 0.76) for 15 s: 111/rep.
  Real method limit: two people walking together get one track.

## 104. Evaluation order of filter_pred costs ~2 MOTA points on G0 (night 18-19/12, analysis only, NOT a change to the evaluation)
- eval/scripts/analysis/evalfilter_variant.py -> analysis_17dec/evalfilter_variant_g0.{csv,log}. Today (coda_eval.filter_pred) predictions in an ignore
  region or outside range are dropped BEFORE matching. Sanity: "today" reproduces e3 FN 3660.6 / FP 1092.8 per rep.
- Variant B (joint matching against scored + ignored GT rows; predictions matched to an ignored row dropped): FN -203, FP -79 per rep,
  MOTA +2.15..+2.32 (FN+FP only, IDSW not recomputed). Variant A (filter only unmatched predictions, upper bound for FN): FN -240, FP 0.
  Largest in 16_w1 (FN -76), 10_w2 (-47), 10_w1 (-40). Why B also lowers FP by 79 is not verified yet (likely box-only "near" ignore rows).
- This touches every method's e3 numbers in the paper: NOT changed here (frozen evaluation; any change = user decision + tag + erratum).
  Passed to the coordinator via COORDINATION row EVF.
- FP -79 of variant B, checked on G0 r1 16_w1 / 10_w4 / w1: today's FP lying within 1 m of an IGNORED disc row at the scored grid tick =
  28 / 21 / 10 (median distance 0.19 / 0.18 / 0.13 m; only 2 near-box rows). These should have been ignored. Likely cause (code reading,
  not yet confirmed row by row): filter_pred tests the ignore disc at the frame nearest to the prediction's OWN stamp, while sample_pred
  scores it at the grid tick (latest prediction before the tick, up to max_pred_age), so the two can use different annotated frames.

## 105. Walking pairs on G0 (night 18-19/12, analysis only)
- eval/scripts/analysis/pairs_g0.py -> analysis_17dec/pairs_g0.{csv.gz,log}: moving scored GT rows missed while the nearest other GT (<= 1.2 m) is
  matched: 330.6/rep (~2.6 MOTA pt), all pedestrians, neighbour moving in 325; distance 0.5-0.8 m 118, 0.8-1.0 m 129, 1.0-1.2 m 84.
  Windows: 16_w1 137, 10_w4 129, 10_w2 53, w3 11. Out of the camera FOV: 307 of 331 (join with rows_g0). 262 of the rows come from ~5
  pairs lasting >= 2 s (10_w4 16/18, 16_w1 18/17, 10_w2 1/0, 16_w1 37/35).
- 10_w4 r1, GT 16 + 18 (139 ticks with both): ONE fused detection near the pair (<= 0.5 m of either) in 110 ticks, two in 29; of those 29,
  still one track in 17. So the pair is mostly merged at DETECTION (79% of ticks); when it splits, the second detection rarely keeps a track
  (out of FOV an unclassified track needs 4 hits + motion). Note: the per-agent "own fused det within 0.5 m" share (94-98%) counts the
  shared detection of the pair, so it does NOT mean two detections; the per-pair count above is the right measure.
- Candidate dev point (method, LiDAR-only, out of FOV): split a moving cluster whose width fits two people walking side by side, and/or
  let a second detection inside a moving track's footprint start a track faster. Needs a design + A/B with the user's OK.

## 106. User decisions 19/12 morning: evaluation fix (e4) and pair split A/B (Punk session: "Basta che la valutazione abbia senso. E Ok")
- **e4 = e3 + `coda_eval.py --ignore-order joint`** (harness.metrics EvalConfig.pred_gate_fn hook, coda_eval.joint_ignore; default stays
  'before' = every result up to e3). MOTChallenge/KITTI-style ignore handling: before matching only the height filter; on every grid tick the
  predictions are matched jointly against scored GT + the ignored rows of the annotated frame nearest to the TICK (not to the prediction stamp);
  matched to scored = kept, matched to ignored = dropped, unmatched = dropped if inside an ignore region at the tick or outside range / camera /
  extra-ignore (prediction stamp), else FP.
- Check on G0 vehmem2 reps 1 2 3 4 6 x 9 windows (45 files, scratchpad e4/check_e4.py): 'before' reproduces the stored e3 JSONs exactly
  (tp/fn/fp/idsw/num_gt/num_pred/idtp, mota/idf1/hota, merged/full/dynamic_only: 0 differences). 'joint', mean per rep (merged):
  FN 3660.6 -> 3457.8, FP 1092.8 -> 1072.8, IDSW 132.6 -> 140.8, MOTA 61.01 -> 62.72 (+1.71), IDF1 68.80 -> 69.64; every rep +1.65..1.75.
  Smaller than s.104 variant B (+2.2): there the ignore test for unmatched predictions was still taken at the prediction's stamp.
  Dropped per rep: ~4530 matched to an ignored row, ~7 unmatched in an ignore region, ~1390 unmatched outside range.
  Paper tables need every method rescored with e4 + tag + erratum: for the coordinator (COORDINATION EVF).
- Pair split feasibility (eval/scripts/analysis/pair_valley.py, raw LiDAR + DBSCAN emulation; G0 r1 fused boxes):
  fused boxes holding >= 2 moving GT pedestrians: median length 1.28 m, 94% >= 1.05 m (578 rows on r1: 10_w4 234, 16_w1 142, 10_w1 92,
  10_w2 85); boxes of a single walker (nobody within 2 m): median 0.63 m, 2.6% >= 1.05 m.
  Correction to s.105: on 16_w1 the missed walker of a pair mostly has NO detection within 0.5 m (77.6 of 136.8 rows/rep) and is behind the
  neighbour as seen from the robot (76%, ~16 m): occlusion, not a merge. The merge case is mainly 10_w4 (93 rows/rep share the neighbour's
  detection). Realistic ceiling of the split ~1 pt, not 2.6.
- sins v8-pairsplit 5f4a031 (on c9bc2c7 = G0, detector only): pair_split_min_length (default 0 = off), profile coda_v8ps = coda_v4slg + 1.05 m.
  A/B chain eval/scripts/final/chain_pairsplit_lab.sh (smoke PS r1 10_w4 with counter, then PS x5 x 9 windows vs G0 reps 1 2 3 4 6).

## 107. PS (pair split, sins v8-pairsplit 5f4a031, coda_v8ps) done and scored: e3 25/45, MOTA +1.8, pdprev seq0 VETO; not adopted
- Run: chain_pairsplit_lab.sh 18/12 10:37-14:05 (punk). Build: tracker md5 5e382308890b (= G0 vehmem2), detector md5 62097a3b8b3b.
  48 SANITY OK (smoke + 45 + 2 extra w1 reruns counted by the chain), reruns used: PS 3 (w1 r2 r3 r4, drops > 1%), G0 1 (w1 r4).
  paper-v2 restored (220a266); nodes differing from the backup: none. Profile: coda_v8ps = coda_v4slg + pair_split_min_length 1.05 only.
- Counters (last print per window, every 2000 objects, pair_split_counters.txt): r1 10_w4 796 of 1507 candidates cut, 16_w1 2880 of 4495,
  10_w1 936 of 1947, w1 413 of 842. Stable across reps. The cut fires on far more objects than walking pairs (fused boxes with >= 2 GT
  pedestrians: 578 rows on G0 r1 over all windows, s.106): most cuts hit other 1.05-1.6 m objects (parked bikes on 16_w1 likely; not verified).
- Rule (rq_cmp.py, PS r1..r5 vs G0 r1 r2 r3 r4 r6 renumbered 1..5, results/dev/pairsplit/rq_cmp_ps.txt):
  e3 **25/45 (L 19, T 1), p 0.28, no** (threshold 30/45). Pooled MOTA G0 61.1 -> PS 62.9 (+1.8); seq0 64.2->65.8, seq10 55.8->60.2, seq16 64.1->64.1.
  **pdprev seq0 VETO** (50.1 -> 47.1), as RS (s.96). e3/test 22, e3ib 23, pdprev 21, state 25: no view passes.
  Per window (delta err r1..r5): wins every rep on w1 (-98 -31 -23 -47 -14), 10_w1 (-16 -40 -114 -63 -93), 10_w4 (-78 -91 -262 -50 -14);
  mixed on w2, w3, 10_w2, 10_w3, 10_w5; 16_w1 -299 .. +324.
- Per rep (e3 full): G0 mean FP 1083.2 FN 3661.6 IDSW 134.2 MOTA 61.06; PS mean FP 1061.0 FN 3445.2 IDSW 147.0 MOTA 62.87.
  PS MOTA per rep 62.1 / 63.6 / 63.9 / 63.3 / 61.4 vs G0 60.4 / 60.9 / 58.0 / 62.4 / 63.6.
- Reading: the walking-pair gain is real where pairs are merged (10_w4, 10_w1, w1: 15/15 wins), but the cut is not selective (thousands
  of cuts on still objects) and costs still/parked agents (pdprev seq0 veto). Candidate v2: cut only an object at the predicted position
  of a MOVING (dynamic) track (the detector already subscribes to /sins/tracker/tracks), so parked/still objects are never cut.
  Needs a new A/B with the user's OK.

## 108. PS2 (pair split v2) STOPPED 18/12 15:53 by the user (lab closed until January; relayed by Alienware - SINS)
- User's words, relayed: "Di al punk di interrompere le run adesso, e di salvare i dati per proseguire sull'hard disk. Da oggi il
  laboratorio sarà chiuso fino a gennaio. Quindi gli sviluppi verranno continuati sull'Alienware, mentre il LOQ continuerà a lavorare
  sui numeri del paper".
- Stop: chain_pairsplit2_lab.sh killed by process group between two runs (no ROS process in the container).
  paper-v2 rebuilt (220a266); nodes differing from the backup: none.
- Build: sins 1d90c75, tracker md5 5e382308890b (= G0), detector md5 9eb39be799a6.
  Smoke 10_w4: "pair split: 112 of 149 candidates cut (38089 objects seen, 1330 skipped: no moving track)" (v1: 796 of 1507).
- Completed runs (all SANITY OK, NAS dev/pairsplit2/coda/PS2/<w>_r1): r1 of w1, w2, w3, 10_w1, 10_w2, 10_w4.
  Partial score: results/dev/pairsplit2/partial_r1_vs_g0.txt. err = FP + FN + IDSW, e3 full.

  | window | PS2 r1 | PS v1 r1 | G0 reps 1 2 3 4 6 | PS2 better than |
  |---|---|---|---|---|
  | w1 | 501 | 430 | 528 426 391 443 426 | 1/5 |
  | w2 | 133 | 165 | 149 118 107 129 100 | 1/5 |
  | w3 | 35 | 35 | 34 41 25 19 25 | 1/5 |
  | 10_w1 | 367 | 485 | 501 464 479 439 452 | 5/5 |
  | 10_w2 | 787 | 770 | 853 765 719 794 757 | 2/5 |
  | 10_w4 | 410 | 449 | 527 557 620 539 418 | 5/5 |

  One rep only: not a verdict.
