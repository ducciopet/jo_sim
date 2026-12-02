# Nested output boxes in paper-v2 (2/12, user question; scoring only on existing finals, rep 1)
Scripts: nested_boxes.py (per run, footprint IoV of published /sins/tracker/tracks pairs), run_nested.sh, summary.py, gt_match.py (CODa GT).
- Inner boxes (IoV > 0.5 / > 0.9) as % of published boxes: CODa dev 2.6/1.1, exposed 3.2/1.3, unseen 3.6/1.4, lab 3.8/1.1, KITTI 4.6/1.7,
  JRDB 3.9/1.8, DOALS 4.6/2.3. Frames with >= 1 pair: 49-97% (KITTI 97%). ~95% of pairs static-static unclassified.
- CODa vs GT: 84-94% on no GT object (clutter), 4-13% same GT object (fragmentation), 0-0.8% two GT objects, 1.7-3% one annotated + clutter.
  Pairs both D/PD: 80-89% same GT object. Same-object pairs: vehicles ~700, pedestrians 128, bikes 69. Annotated pedestrian INSIDE a clutter
  box: 167 (75 at IoV > 0.9), bike 23 (the risk case of an unconditional merge).
- Fusion logs (det.log, all objects): contained child not merged for lack of evidence 0.4-2.3 per scan (0.5-1.7% of objects); nested pairs left
  in the output 0.8-5.6 per scan (KITTI highest).
- Code: a nested child merges only with a new source or points within fusion_nest_attach_dist 0.4 m; same-LiDAR DBSCAN clusters are farther than
  eps apart by construction, so same-sensor nested fragments never merge.

## Follow-up after the paper and lab sessions' review (2/12)
- 167 risk pairs (annotated pedestrian inside an unannotated clutter box): 78 have an inner box classified "person" (most likely the designed
  refinement cut: the clutter remainder is re-clustered around the person, dbscan_detector_node.cpp ~1698-1730), 89 an unclassified inner box
  (person with no mask inside clutter: the real swallow risk of a merge).
- Same-GT-object vehicle pairs by footprint containment: 0.5-0.8: 444 (60%), 0.8-0.9: 79, >= 0.9: 216 (29%). A ">= 0.9 regardless of evidence"
  rule would touch under a third of the vehicle fragmentation; most fragments overlap partially (Phase 2 candidates need >= 0.8 footprint and
  >= 0.6 height containment).
- Lab session: any merge must sit in Phase 2 (before refinement) so a mask still re-splits; the tracker may only veto merges that swallow a
  confirmed classified or motion-earned PD track; "leaves" split only when a child has evidence; static/class anchors (0.5 m) break if a merge
  moves a still agent's box; a Phase-2 change invalidates ablation arms M and A (rerun on the new tag).
- Paper session: refinement rejects cuts keeping < 35% of the object's points (yolo_refine_min_retention), so a person swallowed by a hedge
  stays swallowed even with a mask; OBB containment includes empty space (notch, shelter); test a range-adaptive point gap (a few ring spacings,
  > DBSCAN eps 0.18-0.45 m) instead of box containment; A/B metrics: swallow rate, false D on clutter, vehicle IDSW at FOV crossings, rejected cuts.
