# M-detector KITTI: rerun of the 2 truncated runs (Dell, 5/12 18:50-19:03, user OK in the Dell session)
Image mdetector-noetic:upstream, Dell id ca9508010970 (source and dynfilter binary identical to the laptop image, Dell RUN_NOTES.md).
NAS derived/sins_final_v2/dev/kitti_baselines_rerun_dell/mdetector_out/ (md5 verified); truncated originals untouched.
Scores: Dell eval/results/final_v2/dell_5dec/mdet_rerun/{e3,e3_r25,e3_r20}/ (+ NAS derived/final_v2_dell_5dec/mdet_rerun/).
- 0001 rep 1: complete (441/442 scans, sibling reps 442). MOTA@40 -90.86 (truncated) -> -115.40
- 0004 rep 3: try 1 crashed again (242/313, kept as _try1), try 2 complete (313). MOTA@40 -564.05 -> -629.00
- crash accounting, 21-seq tracking runs: 3 crashed tries in 65 (0001 r1, 0004 r3 twice); each repeated until complete (once for 0001, twice for 0004)
Pooled M-detector KITTI, mean of 3 reps: @40 m -150.21 -> -150.93; @25 m -196.10 -> -197.07; @20 m -242.84 -> -244.08.
The truncated runs understated M-detector's FP (silent last scans); conclusions unchanged (SINS paper-v2 @40 m: -4.5).
