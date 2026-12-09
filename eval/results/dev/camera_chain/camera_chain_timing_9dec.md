# Camera-chain timing, laptop (hostname duccio), paper-v2 220a266 rebuilt (preprocessing md5 = backup c582d7fa), lab 1950, 9/12/2026

1. **Sensor side (lab bag, record time minus header stamp).** Colour image 39.6 ms, depth 40.1 ms, Velodyne 49.2 ms (medians). The camera stream is 30 Hz, the LiDAR 10 Hz. The asymmetry between the two sensors is about 10 ms only.
2. **Replay with a wall-clock recorder** (bags/smoke/latency/W_1950, R_1950).
   - Healthy part (first 240 leaves): image arrival to leaf arrival median 55 ms, p90 64 ms.
   - Scan arrival to /sins/lidar/processed 4 ms; scan arrival to tracks published 14 ms (medians).
   - Leaves come at 10 Hz, one per three images.
   - So at fusion time the leaf of the same instant is still about 40 ms away. The fusion uses the previous one, ~100 ms older (detector log: scan - leaf stamp median 101.5 ms).
3. **Desync under load.** At about 25 s into the run the camera chain jumped to image to leaf 430 ms, and it stayed there to the end.
   - preprocessing "leaf sync: depth-detection stamp gap median 200 ms, within tol 0%": the leaves are built on a depth frame 200 ms off.
   - Two replays without the extra recorder (P1, P2): within tolerance 95-100% throughout.
   - Every earlier laptop log (CODa LS/MM2/HB runs, lab 1947 smoke): 92-100%.
   - Hypothesis: load makes the YOLO input queue back up (subscription depth 10 at 30 Hz, about 330 ms), and it does not recover.
   - Audit of the lab-PC final runs requested (leaf_sync_audit_9dec): is the bimodal 1950 the desync runs?
4. **Lab-PC audit (leaf_sync_audit_9dec, a1a5c6b3): the hypothesis is rejected.**
   - The 10 low-MOTA runs (all 1950, 80.4-88.1) have no desync: min within tol is 91-99%.
   - The desync occurs in 13 of 108 lab runs (1945 ×10, 1952 ×3) and never recovers, but those runs keep normal MOTA (96.1-99.6, 93.3-93.8).
   - CODa: 72 runs, no desync.
   - So the 1950 bimodality has another cause. The desync is a robustness bug in the camera input queue with no measured effect on the results; the fix (newest-frame input) is left for after the freeze.
