# Paper A8: map experiment on paper-v2 (lab, 05/12/2026)

- Runs: eval/scripts/final/run_map_v2.sh (36 GLIM runs, 6 lab seqs x none / none2 / SINS v2 D / SINS v2 D+PD / Dynablox / LV-DOT),
  protocol of the r9a maps (run_glim_map.sh, map_eval.py unchanged). Map bags: NAS derived/sins_map_v2/<seq>.
- Results: map_v2_<seq>.json, eval/tables/map_v2.csv; extras (static kept at 0.8 m) map_extras_v2.json. Numbers: lab_queue 77.
- Frame-wise masking baseline (S2 boxes per scan) and mocap ORACLE: **not run (pose offset)**. GLIM moves the detector's boxes
  from odom to the LiDAR frame with its own pose, and GLIM's pose and the shared EKF odometry differ by 0.2-0.5 m scan by scan
  (S2 boxes 0.37-0.5 m from the nearest scan point, median, 1945). Raw boxes with no margin would be unfair to both variants;
  the deployed rejection absorbs part of the offset with its 0.4 m margin and velocity inflation. Decision 06/12 (laptop session,
  left to it by the user): skip. Tools kept: eval/map_obstacles_oracle.py, eval/scripts/analysis/map_extras_v2.py --masking
  (diagnostic only).
