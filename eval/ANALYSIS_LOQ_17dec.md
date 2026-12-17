# SINS today and its limits — independent analysis (LOQ - SINS, 17/12/2026, no runs)

Basis: G0 = coda_v4slg on sins c9bc2c7 (VM off), CODa dev 9 windows, 5 reps (vehmem2 r1 2 3 4 6), e3 view (merged labels,
1 m gate, 10 Hz). Per rep: FN 3661, FP 1093, IDSW 133, pooled MOTA 61.1 (median per rep 60.9, rep spread ~1.5 MOTA;
G0 r3 is a bad run at 58.0). Sources: vehmem2/gaps6, stillmem*/, racksplit/, punk DISP (60d07fd6).

## 1. How SINS works (G0 vs paper-v2)

One pipeline, one YOLO per camera, LiDAR always on:
1. Preprocessing: crop, ground removal (grid/RANSAC), point budget; DBSCAN clusters -> oriented boxes.
2. Camera leaves: YOLO-seg masks; the LiDAR points of the scan are put into the masks at scan time (scan leaf, on
   time), with temporal/spatial alignment; the mask adds, splits or completes a cluster, and since V7e (gated cut,
   adopted 14/12) it never cuts a box that already fits.
3. Fusion: one object per cluster/leaf, with this tick's YOLO class and YOLO track id.
4. Tracker: KF + global one-to-one association (confirmed-track bonus, duplicate suppression), per-track class vote
   with debounce, motion evidence (KF speed, point-surface shift vote, disocclusion veto, travel proof). Published
   states: dynamic (D), potentially dynamic (PD = movable class at rest), static; tracks of movable classes persist
   out of the FOV.
paper-v2 (sins 220a266) is v1 + NW + C7, frozen for the paper. G0 adds the post-freeze dev line: scan leaf + gated cut
(V7e) and the seq 10 stereo time correction. All later switches (VM, SM, RS) are off in G0. [Corrected 17/12 after the punk comparison 52e0f9b3: exit class (track_exit_class_heir) is NOT in coda_v4slg.]

## 2. Limits ranked by metric cost (per rep, 9 dev windows, ~4890 errors)

**L1. Parked bikes in the 16_w1 rack — ~1470 FN (30% of all errors), 1 window.**
16_w1 alone has 2091 FN/rep (57% of all FN). Rider FN in FOV and still: 1709. Causes: displaced 1-2.5 m 695 (punk DISP:
almost all are bikes without their own box next to a correctly matched neighbour, not offset boxes), static 385,
swallowed 336, no track 168, no detection 210. LOQ diagnosis: the swallowed bikes have a GT neighbour at 0.34-0.55 m (medians per arm; all 16_w1 rack bikes: NN median 0.65 m, p25 0.47 m, punk 56b8d33a); 58% of the swallowed are merged
in one LiDAR cluster, the rest have their own detection but the neighbour's track is the one matched; YOLO gives ~1
box per 5 rack bikes (0.9 boxes vs 4.5 GT bikes in the image), so no mask can separate them. Type: mostly structural
(sensor resolution + image overlap + annotation of each bike as an agent), partly an evaluation artefact (one 1 m gate
on objects 0.45 m apart). The user declared the rack pathological and out of scope (17/12). Next: none in the method;
in the paper, report 16_w1 with and without the rack, or state it as a limitation.

**L2. Moving pedestrians out of the camera FOV — ~1000 FN.**
Pedestrian FN out of FOV and moving: 1009 (displaced 344 and swallowed 244 overall for pedestrians, many in groups:
235 of the 306 'displaced' pedestrians walk in groups). Out of FOV there is no class, so motion evidence alone must
start and keep the track; groups merge in one cluster. Type: fixable in part (group splitting by LiDAR geometry/
height profile, longer persistence of a classified track leaving the FOV), structural for people never seen by the
camera. Next: per-window audit of 10_w2/10_w4 (281 + 68 pedestrians 'published as static'), see L3.

**L3. Agents published as static — 1020 FN (477 pedestrians, 385 riders, 158 vehicles).**
Concentrated: 16_w1 riders 349 (rack, L1), 10_w2 pedestrians 281, 16_w1 pedestrians 91, 10_w4 68. A still person or
bike that never got a movable class (YOLO missed or out of FOV) is static by design (PD needs a movable class). Type:
fixable where the class exists but is lost (class hand-over at fragment/merge, exit class already adopted); structural
where the camera never saw the agent. Next: on 10_w2, split the 281 by 'ever classified' vs 'never classified'.

**L4. Clutter FP — 788 'no GT within 2.5 m'.**
Top windows 10_w1 279, 10_w2 207, 10_w4 152, w1 151; 10_w3 is 16-273 per rep, driven by pieces of a 9.8 m
delivery truck (annotated; punk 2f5ffeeb) out of FOV (ignored in e3 only as a 1 m disc; with the box ignore, view e3ib, its std drops 121 -> 4).
Type: partly evaluation artefact (1 m ignore disc on a large annotated truck; punk split: ~220 artefact, ~120 probable GT omissions, ~450 ours), partly method (fragments of large objects
published as PD/D). Next: e3ib as the main dev view for A/Bs (it removes the largest noise source), then fragment
audit on 10_w1.

**L5. Detection misses — 467 'no detection', 329 'detected, no track'.** Spread over classes; at range and under
occlusion. Largely structural (beams per object), small and diffuse; no single fix.

**L6. IDSW 133.** Pedestrian reacquisitions 38, rider replaced 20, vehicle swaps 15 (10_w4). VM2 fixed vehicle swaps
(15 -> 4) but added as many errors elsewhere. Small in MOTA; matters for IDF1.

## 3. What the rejected dev experiments teach (15-17/12)

- **Noise floor.** One arm spreads 3-5 MOTA across reps; G0 r3 alone moves 16_w1 by ~280 errors and 10_w3 by ~250.
  The VM2 "+2.2" (3 reps) became -0.2 on 5. Window-level gains (10_w3 truck, 16_w1 static) were rep noise in SM, SM2,
  SM3 and RS. Rule confirmed: effects < 2 MOTA need >= 5 reps, and per-window claims need per-rep checks (medians,
  bad-run exclusion), not means.
- **Memory of shape (SM/SM2/SM3) is neutral.** Median MOTA 60.9 (G0) vs 61.5/61.8/61.7; SM3 is the first variant
  without veto. It fixes nothing large because the largest errors are not partial views of one object.
- **Look-alike neighbours break geometric priors.** SM lost parked bikes to a neighbour's memory (pdprev seq 0 veto);
  RS split single bikes on seq 0 (pdprev 50.1 -> 44.3) while cutting only 17 of ~400 rack objects. Any rule based on
  size/width cannot tell one bike seen obliquely (0.72 m) from two bikes side by side.
- **Vehicle memory (VM/VM2)** fixes vehicles (~7% of errors) and moves the same amount into swallowed pedestrians:
  merges must never cross a moving or classified neighbour.
- **Tracker is not the bottleneck for clustered agents.** S3dbg CSV: every rack bike with its own detection has its
  own track; the loss is the match to the neighbour.

## 4. Summary

| limit | cost/rep | type | next |
|---|---|---|---|
| L1 rack bikes 16_w1 | ~1470 FN | structural + eval | out of scope (user); report with/without |
| L2 moving peds out of FOV, groups | ~1000 FN | part fixable | group split, FOV-exit persistence |
| L3 published static | ~1020 FN (overlaps L1) | part fixable | 10_w2 classified vs never classified |
| L4 clutter FP | ~790 FP | part eval | e3ib for A/Bs; 10_w1 fragment audit |
| L5 misses | ~800 FN | structural | none |
| L6 IDSW | 133 | small | none before submission |

Outside L1, the remaining fixable mass is L2 + the non-rack part of L3 (~1500 errors/rep, ~10 MOTA). Each needs a
per-window audit before any new switch, and any A/B uses e3ib, 5 reps, medians.
