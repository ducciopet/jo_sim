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
