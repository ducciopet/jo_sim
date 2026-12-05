# A2 / L3 KITTI failure analysis (Dell D7 item 5, 5/12; Dell eval/results/final_v2/dell_5dec/kitti_fail/, script kitti_fp_dell.py on the Dell)
Existing runs only: SINS v2 S2, 21 seqs x 3 reps, e3 view (40 m, camera FOV, ignore-undefined). Sealed v2pbjgft NOT opened.

## Part 1: false positives of SINS v2 (own re-matching 41941 FP rows vs 41780 in the e3 JSONs, +0.4%)
- by track class at that tick: vehicle 44.7%, bike 17.3%, person 16.8%, no class 21.2%
- by range: 0-10 m 13.2%, 10-20 m 29.9%, 20-30 m 38.1%, 30-40 m 18.7%
- by type (fp_split, R 2.5 m): never 35.1%, displaced 36.9%, left 15.4%, duplicate 7.4%, agent_not_scored 5.2%
- never confirmed by the camera (track never had a class in the run): 5.7% of FP (10.2% at 0-10 m); 94.3% are camera-labelled tracks
- reading: KITTI FPs are not LiDAR-only clutter; mostly camera-labelled vehicles at 20-30 m that the KITTI GT does not score there/then
  (never + left = 50%) or boxes off a real object (displaced 37%). Caveat: YOLO 2D not recorded in the KITTI runs; "confirmed" = published track class.

## Part 2: why only 37% of CenterPoint (CODa weights) pedestrians fall in a YOLO person box
- 31597 CP pedestrian dets (score > 0.3) project into the image at depth >= 3 m; 37.3% inside a YOLO person box (reproduced)
- only 30.1% match a GT pedestrian (<= 1 m). GT-matched: 87.6% in a YOLO box; not GT-matched: 15.6%
- YOLO is not the cause: 86.1% of GT pedestrian rows in the image have a YOLO person box on their centre
- 0% sequences (0003, 0005, 0006, 0008, 0009, 0018, 0020): CP pedestrian dets with (almost) no annotated pedestrian = CP false positives;
  where pedestrians exist (0002, 0016, 0017) agreement 43-82% = the GT match rate; 0019 alone is 57% of the dets
- conclusion: the 37% is the cross-domain precision of CP pedestrians on KITTI seen through the camera (poles, trees, bushes, parked bikes)
- caveat: GT = 'Pedestrian' only (Person_sitting, Cyclist excluded); GT is FOV-cut
