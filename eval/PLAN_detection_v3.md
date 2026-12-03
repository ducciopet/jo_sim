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

## Shape memory after FOV exit (user 3/12): opinions and synthesis
Four opinions collected: the lab session, the paper session, a literature agent and a code-review agent.
- **Why FP (5bd56cb) failed.** It raised false positives (seq 0 767 -> 1163, seq 10 3159 -> 4247) while FN stayed flat. The code review found these mechanisms:
  - a matched piece became the track: `tr.size` and the KF centre were set from the piece, so the published box was off-centre (FP + FN);
  - the footprint followed a KF that the piece jumps corrupted;
  - there was no stillness, class or age condition;
  - the footprint only grew;
  - spawns were blocked.
- **Consensus.**
  - Memory = points or voxels accumulated only from in-FOV, YOLO-classed detections, only while the track is still.
  - Merge evidence is surface fit (>= ~70% of a piece's points within ~0.15-0.2 m of the remembered surface), not containment.
  - Pieces are merged into one detection BEFORE association: they never keep a track alive by themselves and never block spawns.
  - The box and KF update come from the memory, not from the piece.
  - Motion onset: a rigid offset of the pieces vs the memory > 0.3 m for 2-3 scans releases it.
  - Free-space (see-through) evidence drops the memory.
- **Where.**
  - Lab, paper and code review: in the tracker. The detector only gets a box and a velocity per track, one scan late.
  - Literature (Held 2016): merge at segmentation level, never as track life-support.
  - Synthesis: the memory is held by the track; the merge is a pre-association pass in the tracker (mergeFragments).
- **Class-agnostic.** The same rule applies to every class. Persons and bikes rarely fragment and are not rigid, so the memory matters only above the fragmentation scale. Every reviewer suggests a geometric condition (extent > ~1.5 m) instead of class names.
- **Before designing (paper session).** Split the FPs FP added into (i) boxes where no GT ever was vs (ii) GT that had left. (i) is fixed by "classed only"; (ii) by the free-space check.
- **Freeze.** Any adoption is a declared v3 (new tag) and would require re-running ablation arms M/A. Time-box: 2 days. Kill criterion: FP on seq 0/10 not back to <= B0 with FN no worse.

## Step 1 verdict (3/12 12:20): yolo_leaf_mask_merge alone = no effect
Detection over 3 reps, CODa dev, compared with the 12-replica range (ref):

| class / FOV | metric | MM r1 | MM r2 | MM r3 | ref range |
|---|---|---|---|---|---|
| vehicle in | fragmented | 66.3 | 69.8 | 72.3 | 67.0-72.6 |
| vehicle in | one_good | 24.6 | 21.3 | 19.4 | 17.6-25.0 |

- Vehicles out of FOV, persons and bikes: inside the ref range too (bikes out of FOV fragmented 21.5-21.9 vs max 21.7, i.e. at the edge).
- Not adopted on its own. Cause (frag_diag + fusion log): late leaves are class-only, so the mask never reached the LiDAR pieces. That is step 1b (late-leaf static check), running.
