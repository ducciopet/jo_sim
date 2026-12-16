# Future work: lines already started (tracker, updated 11/12/2026 evening)

The paper is frozen on paper-v2 (sins 220a266). Everything below lives **after** the paper.

- Code lives on sins branches; every switch is default off, so paper-v2 behaviour is unchanged.
- Decision rule: CODa dev A/B ×3, 19/27 paired wins and no per-sequence veto.
- Update this file whenever a line moves. The paper's future-work sentences are listed at the end.

## In progress

| # | Line | Where (code / profiles) | Status | Next step |
|---|---|---|---|---|
| 1 | **Scan leaf**: YOLO masks applied to the scan's own LiDAR points, aligned in time and space (pose at image stamp, skew/distortion, ByteTrack-velocity motion compensation, own-scan wait, edge leaves give class only) | sins `v4-scanleaf` (34d1cfa → abc0031); profiles `coda_v4sl*`; notes `eval/results/dev/scanleaf/scanleaf_10dec.md` | V7 (fixed stereo 0.1) stopped 21/81. V7b (online offset, stereo start 0.35) rejected: 10/27, MOTA −2.3, veto seq 16. Seq 10 improved (+1.7). The likely confound is the wrong stereo offset outside seq 10. | **V7c rejected as run** (11/12, measured offsets): SLX 11/27 MOTA -1.2, SLXF 10/27 MOTA +0.3, both veto seq 16; seq 0 +3.5..4.2; ID switches 135 -> 243 / 196. Diagnosed 11/12: extra ID switches = stacked residues of the leaf cut. **Fix `yolo_refine_rejoin_stacked` (650458c)**: Dell smoke 16_w1 SLX -> SLXR MOTA 61.3 -> 64.4, IDSW 145 -> 50, stacked pairs 344 -> 18 (= B0). **V7d rejected 11/12** (Dell, B0 vs SLXR x3): e3 14/27, MOTA 59.0 -> 59.3, veto seq 16 test (61.6 -> 60.3); IDSW 161 -> 142 (rejoin fixed the V7c damage), pdprev +1.8, seq 0 +2.2; persons displaced by the cut +82. Cut audit 11/12: 86% of person cuts on boxes that already fit. **V7e gated cut (sins v4-cutgate 608c0bf) ADOPTED by the user 14/12** (e3 16/27, below rule 19, accepted), MOTA 59.1 -> 60.3 (+1.1), FP/FN/IDSW all down, no veto; persons displaced 1-2.5 m +136. Next: find the displacement source (fragment join? timing profile?) on the logs. Still open: completion of LiDAR-shadowed objects from mask/depth points (lab mounting) |
| 2 | **Footprint cut**: a leaf cuts its object by footprint at any height (masks miss legs) | same branch, `yolo_refine_footprint_cut`; arms SLF / SLWF / SLXF | Reduces the person splits seen with on-time leaves, but has not won on its own | V7c: with the cut MOTA +0.3 and fewer FP / ID switches than without, but still 10/27 + veto seq 16 |
| 3 | **Camera time offset, online estimator** (`yolo_scan_leaf_offset_auto`): scale-free mask-vs-LiDAR centroid score over −1..+1 s, switching only on a clear, significant minimum | `v4-scanleaf` 0c84b28 | Follows injected shifts correctly (+0.2 s recovered, KITTI 0). **Not reliable in absolute value**: it gave front −0.95 in V7b and +0.35 on seq 16, where the GT says about 0 | Validate against the GT-vs-YOLO offsets per window (item 4) before any use; consider it a calibration tool rather than an always-on switch |
| 4 | **CODa camera offsets, measured** (GT boxes vs YOLO, per window) | `eval/analysis/coda_cam_offset` (03856600) | Front ZED aligned (−0.1..0 s). Stereo +0.3..0.5 s on seq 10, about 0 elsewhere. Seq 0 / 2_w1 not scored (GT–odometry frame issue?) | **14/12: confirmed WITHOUT GT or YOLO** (`flow_lag.py`, image motion vs LiDAR yaw rate): seq 10 stereo +0.34/+0.38/+0.40/+0.44/+0.36 s (corr 0.93-0.98 vs 0.11-0.56 at 0); front ZED -0.08..-0.10; seq 0/3/11/16 stereo within 0.06 s (seq 0 now measured). It is the CODa stereo frames of seq 10, not our code. Fix in the INPUT (`coda_stereo_bag.py --time-offset 0.38`, bags coda10_<w>_stereo_tc: frames delivered when captured, for every method) so that seq 10 needs no own profile; A/B P (coda_v4slg10) vs T (coda_v4slg + _stereo_tc) on the laptop 14/12, x2: e3 55.0 -> 57.6, T better 7/10, 10_w5 worse, IDSW 47 -> 79 (open). Corrected bags also on NAS coda_windows. **ADOPTED by the user 14/12**: seq 10 runs use the _stereo_tc bags and the single profile (coda_v4slg10 retired); B0 and the camera baselines on seq 10 must use the _stereo_tc bags too. Was: fix seq 0. Then either restamp the seq-10 stereo bags (conversion bug in `coda_stereo_bag.py`) or keep per-sequence offsets. Decide with the user whether this needs a note in the paper (it affects every camera-based method equally) |
| 5 | **YOLO `outputs_only`**: detections and mask published first, no annotated image | `v4-scanleaf` | Stereo own-scan leaves 40–64% → 93–97% | Keep with the scan leaf; measure latency on the laptop |
| 6 | **Leaf-sync stall fix** (reliable masks + own-detection mask) | sins 3c5a4f8 (`yolo_mask_reliable`, `yolo_leaf_sync_own_mask`) | Verified (stuck 2/2 → healthy 2/2); in every V7 profile | Turn on in the next released version |
| 7 | **Exit-class heir**: a track born outside the FOV near a lost classified track inherits its class | sins `v3-exitclass` 618e6da, `coda_v3xc` | **Passed** on CODa dev (19/27, MOTA +0.7, no veto); not in the paper (freeze) | Candidate for the next version (V7c did not pass) |

## Planned, not started (user's design, 10/12)

| # | Line | Notes |
|---|---|---|
| 8 | **Multi-view car box + memory** (14/12: `track_vehicle_memory`, sins v5-vehmem fe97a8b. **15/12 lab verdicts vs G0 coda_v4slg, none adopted**: VM 13/27, MOTA -2.3, vetoes seq 0/10; IDSW 10_w4 30 -> 19 but 10_w1 FN +165/rep on dynamic rows; vm_diag: views of over-merged clusters (up to 14 m) swallowed moving pedestrians out of FOV (~3000 merges/run on 10_w1). **VM2 (c9bc2c7: class length cap + motion veto), lab 15/12**: e3 14/27 (rule not met), pooled MOTA 59.8 -> 62.0 (+2.2), no e3 veto, test +3.0, state +2.3, pdprev +1.8 but seq 0 veto (49.7 -> 46.5); FP -200/rep; IDSW 10_w4 37 -> 18, 10_w1 14 -> 20; 16_w1 losses = person 18 again (displacement, as V7e). Lab latency p90 w1 up (G0 101-126, VM 126-175 ms; lab is not the latency machine). **VM2b (reps 4-6, lab 15/12)**: on 45 pairs e3 19/45 (p 0.88), pooled MOTA G0 61.1 vs VM 60.9, pdprev seq 0 veto -> the +2.2 of reps 1-3 was rep-to-rep noise (each arm spreads 3-5 MOTA points across reps). NOT ADOPTED. Kept: fewer vehicle IDSW on 10_w4 in every rep (14-26 vs 19-48). Fix e94794d (classified bikes/persons keep their pieces) built for pdprev seq 0, not run. Lesson: decisions under ~2 MOTA need >= 5 reps. Gap analysis (gaps6, 10a850ef): vehicles are ~7% of the ~4890 errors/rep; VM fixes them (vehicle swaps 15->4, duplicates 49->15) but adds the same amount elsewhere (swallowed FN +63, clutter FP +51). Biggest open targets: still riders in FOV on 16_w1 (~1700 FN/rep), moving pedestrians out of FOV (~1000), displaced boxes (~1100 FN + 270 FP); run-to-run instability of 10_w3 (G0 errors 16-278) and 16_w1. Noise diagnosis (laptop 15/12, ignbox_noise.py): 10_w3 instability = pieces of a 9.8 m Delivery Truck out of FOV (ignored in e3 only as a 1 m disc, pieces 3 m from its centre count as FP); with --ignore-box (view e3ib) 10_w3 std 121 -> 4 errors, pooled MOTA std across reps 2.1 -> 1.5 (G0), VM2 verdict unchanged (17/45). 16_w1: deterministic except one bad run (G0 r3, bikes published as static) and person 18. 16_w1 still riders = 14 parked bikes (rack), ~1470 FN/rep: displaced 552, static 336, swallowed 281, no detection 156, no track 144 -> candidate: split rack clusters with per-bike YOLO boxes (mask split). **SM still-object shape memory (user idea 15/12, sins v6-stillmem 55969c0, lab 16/12)**: e3 21/45, pooled MOTA 61.1 -> 61.3, pdprev seq 0 veto 50.1 -> 41.3; truck 10_w3 FP 108 -> 66, 16_w1 rider 'published static' 349 -> 285; ~1 ms/scan. Loss = parked bikes out of FOV on 0_w1 losing their own track to a neighbour's memory -> fix 2ec9440. **SM2 (lab 16/12)**: e3 19/45, MOTA 61.1 -> 61.2, pdprev seq 0 veto still (50.1 -> 42.0): the loss is the in-FOV rack of parked bikes on 0_w1 (tracks fragmented: 'detected, no track' 19 -> 44/rep, rider replaced 15 -> 25); gains kept: 10_w3 truck FP 108 -> 67, 10_w4 IDSW 35 -> 22, 16_w1 riders static 340 -> 281. -> SM3 f38910f (coda_v6sml): memory used only for shapes >= 2.5 m and within the class length (needs OK). Old switches on the new base: FM 2/27 (-11.4, FN +1700: merges separate objects; also world-axis footprint bug), AP 10/27 (+0.0), SA 14/27 (-0.9, veto seq 10)): accumulate the mask-selected LiDAR points of one ByteTrack id over views into a complete box; keep parked cars in memory after FOV exit | Needs on-time masks (item 1). Shape memory SM was rejected on 5/12: there the memory is built only from same-instant mask points, is never life support, and merges before association |
| 9 | **Motion onset out of FOV**: memory-anchored detection of a parked car that starts moving (rigid offset of its clusters, freed old position), giving footprint, velocity and D | Anchored to a known object, unlike the velocity grouping R12P rejected on 13/11 |
| 10 | **Merge vehicle fragments after FOV exit by common velocity** (user's idea) | Restricted to pieces of a known moving object (item 9); R12P (global motion groups) lost 14.6 on seq 0 |
| 11 | **ByteTrack as prior for 3D tracking/classification** (instant 2D motion, identity) | Partly used (motion compensation in item 1); not yet a tracker prior |
| 12 | Lighter mask message (8/16-bit labels), faster leaf build | About −10 ms. Only worth it if item 1 needs it |

## Closed (kept for the record)

- **Retro fusion (V6).** Rejected 10/12: MOTA 59.8 → 43.7, over-splits single persons.
- **Late-leaf unique gate (V4).** Rejected 8/12.
- **Fast DBSCAN.** Identical output, gain too small.
- **TensorRT FP16.** Not adopted: inference 6.1 → 3.5 ms at 640; outputs shift at 1280.
- **KITTI.** Real-time profile `paper-v2-krt` exists; KITTI is out of the first submission (text in `SINS_paper/reserve/`); re-add if reviewers ask.

## Experiments still to record

- **ForeLab**, 4 people with mocap: paper Exp 4 and static-map Exp 5 (GLIM maps for none / Dynablox / LV-DOT / SINS D / SINS D+PD). Waiting for the mocap helmets.

## Repository

- `ducciopet/sins` is public: README, `cfg/paper_*`, release `paper-v2` with demo clips.
- To decide: license; the `jo_msgs` dependency is not public.

## Paper future-work sentences (keep consistent)

- Using late YOLO masks to split the clusters they cover (from V6).
- Add items 1/8/9 when results exist.

## ByteTrack 2D information in the tracker (user 14/12, not started)
Today the 2D ByteTrack id reaches the tracker (yolo_track_id in the detection's class hypothesis score) and is used only to decay semantic evidence (decaySemanticEvidence). Ideas, each physical, switchable, default off, A/B x3:
1. Carry class (and identity) across a 3D track switch when the 2D id is the same (V7e person 18 on 16_w1: class lost at #1696 -> #1897 1 s before the FOV exit).
2. Early dynamic state from camera motion evidence (user): a ByteTrack track whose image box moves consistently (ego-motion compensated with depth / LiDAR range) gives motion evidence before the LiDAR velocity is confident, so the 3D track can be initialised dynamic without waiting N_D scans. Measure the D-state delay (first D publication vs GT onset) before and after.
3. Join 3D fragments that carry the same 2D id; split a cluster that carries two 2D ids.
4. Keep identity through short 3D occlusions while the 2D id persists.
