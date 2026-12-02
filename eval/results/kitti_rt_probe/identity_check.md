# Identity check: sins f82f5d4 (switches off) vs paper-v2 220a266 (2/12/2026, laptop, user OK)

1. **Live replay is not a valid identity test.** CODa 0_w1 was replayed with the paper-v2 profile, recording /sins/lidar/processed.
   - The same binary twice (f82f5d4): 428/430 scans differ, point count differs by a median 0.6% and a p90 5.6%.
   - The cause is run-to-run timing (odometry/camera arrival), as already seen for the tracker.
   - A vs B: median 1.2-1.9%, p90 15%. Only one A run is valid, so this is not conclusive either way.
2. **Deterministic test (eval/analysis/identity_check/idtest.cpp).** The 220a266 GroundGrid header and the f82f5d4 one are compiled side by side and fed the same 600 CODa 0_w1 scans with odometry poses (dump.py).
   - The new header was run twice, with flat_cells off and with it on.
   - Radius 25 m: 0/600 scans with any differing cell, 0 of 10,482,510 height-above-ground probes differing (bitwise), both modes.
   - Radius 45 m (KITTI size): the same, 0 differences.
3. **Rest of the diff (preprocessing_node.cpp), by inspection.**
   - With downsample_leaf_jump false, the budget voxel still does `leaf *= 1.1f`.
   - The timing and counting code runs only under preproc_pass_timing; outside it, only unused steady_clock reads remain.
   - Odometry, pass order and all published data are unchanged.

**Verdict:** with every new switch off, f82f5d4 computes the same output as paper-v2. CODa, lab, DOALS and JRDB results stay valid with the new binary.
