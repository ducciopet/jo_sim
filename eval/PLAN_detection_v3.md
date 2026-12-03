# Plan: detection first, then tracking (user 2/12/2026)

User rule (2/12): proceed in steps; a step is kept ONLY if the DETECTION does not get worse (detection, not the downstream result). A good detection
is the base for tracking and classification. Use the YOLO masks as much as possible, also at the detection stage before the merging if useful.
Every change: switch, default off, class-agnostic, physical; A/B x3 on CODa dev (never tuned on the 6 Qualisys sequences); latency on this laptop.

## Detection gate (new, eval/scripts/analysis/det_quality.py)
Fused detections vs every annotated CODa agent (range <= 20 m, npts >= 1), per class (person / bike / vehicle) and in / out of the camera FOV:
covered, one_good (exactly one box, BEV IoU >= 0.5), fragmented (>= 2 boxes), swallowed (inside a box > 2x its footprint), mean best IoU.
paper-v2 example (CODa 0_w1, B0 r1): vehicles fragmented 55.8%, one_good 21.0%, swallowed 7.5%; persons fragmented 2.3%, swallowed 3.8%.
Gate: vehicles fragmented down and one_good up beyond the B0 spread; persons and bikes: covered and one_good not down, swallowed not up;
in-FOV and out-of-FOV checked separately. Noise floor: the 27 B0/EM/FP/EF runs of chain FOVEXIT share the detector (only tracker switches differ).

## Steps
0. (3/12 morning) FOV-exit tracker fix verdict (fovexit_cmp.py) + detection baseline/noise floor on the 108 FOVEXIT runs.
1. YOLO mask as merge/split evidence at the detection stage (in the camera FOV):
   - merge: LiDAR/depth clusters whose projected points fall in the SAME 2D instance mask (and consistent depth) are one object, even when
     the 3D leaf covers only part of it (vehicles: leaf covers ~46% of the length);
   - split: a cluster whose points fall in two different instance masks is two objects (cat on table, person by a car) - refinement today.
2. Out of the camera FOV (no mask): bridge LiDAR clusters of one body across an UNOBSERVED gap, decided along the LiDAR rays in a range image
   (no return / returns inside the union = occluded -> bridge; background seen through the gap or a foreign cluster in front -> no bridge;
   direct adjacency at a depth step = occlusion boundary -> no bridge), union size plausible; tracker veto for confirmed classified or
   motion-earned PD person/bike-sized tracks. Offline check first on the existing risk pairs (444 partial-overlap car pairs must bridge,
   89 + 78 person-in-clutter pairs must not). A pure point-gap merge was already rejected on 12/11 (pedestrians merged, recall -8..-10).
3. Refinement: accept a low-retention cut when it falls on the joins between merged pieces or on a depth step (a mask always separates a
   person or a cat; it never chops a car seen in part).
4. Combine with the adopted FOV-exit fix -> paper-v3 candidate: downstream A/B x3 (rule 19/27, no veto), then finals on the lab PC (user OK there)
   and rerun of ablation arms M and A.
Not before the freeze: joint multi-sensor point clustering (replaces the whole fusion; flying depth pixels bridge people to walls).

Sources: eval/analysis/nested/README.md (data + paper/lab session reviews), literature review (FLIC skip links, Bogoslavskyi range image,
Held RSS 2016 merge/split, Zhang L-shape), Dell review of the baselines' fusion (LV-DOT union merge, Dynablox proximity merge).

## Status 3/12
- Step 0 done: K3 verdict (no tracker fix, stay paper-v2) and the detection noise floor over 12 replicas (eval/results/dev/detq/fovexit/noise_floor.{txt,json}).
- Step 1 implemented: sins det-maskmerge da69a71, `yolo_leaf_mask_merge` (default off), built in the container (binary kept as preprocessing_node.maskmerge_da69a71; active binary back to paper-v2 c582d7fa). Profile coda_v2mm. Chain eval/scripts/final/chain_maskmerge.sh ready, **not launched: needs the user's OK for laptop runs on 3/12**.
