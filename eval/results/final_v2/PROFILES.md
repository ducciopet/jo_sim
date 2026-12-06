# Final SINS profiles paper-v2 (FROZEN 28/11, user "ok" in the lab-PC session; md5s computed before any v2 final run)

sins paper-v2 = 220a266 (c7-assign-components, fast-forwarded into main and tagged paper-v2). It is paper-v1 (9ea5942)
plus three default-off/unchanged switches: track_reacquire_radius (off), tick_report_every (50 = unchanged),
track_assignment_components (off by default, ON in the _v2 profiles). paper-v1 and its results are untouched.
Each v2 profile = the frozen v1 profile + fusion_timeout_sec 0.05 -> 0.0 (NW, lab_queue 54-55) + track_assignment_components
true (C7, lab_queue 53). Overrides in jo_sim eval/configs/sins/<profile>/overrides.yaml (7c6c4941). The generated cfg
folders are not committed in sins (the tag holds only code); a copy is in eval/results/final_v2/cfg/.
md5 = md5 over the sorted relative paths + contents of sins/cfg/<profile>/ (as make_manifest.py). The v1 folders were
rechecked on 28/11 and still match eval/results/final/PROFILES.md.

| profile | used for | md5 of the generated cfg folder |
|---|---|---|
| coda_vjsye2i2pcar1lccbma_v2 | CODa tuning, CODa 11/12, CODa new 2/3/18 | 5738f9809ccd30145beb72e965e56e7a |
| kitti_tracking_v2 | KITTI tracking | 64a6c8caa05dd220358b5b8b283bd503 |
| doals_v2 | DOALS (LiDAR-only: fusion_timeout has no camera to wait for) | cdb8f1d2570e6280c5fd5f493dc9e829 |
| jrdb_v2 | JRDB | 930a12a000674f8eef01a91781d8a0f0 |
| lab_ucar1lccbma_v2 | Lab Qualisys | 287a207734a2d5cd631a20ad8b6f28f5 |

Harness, load gate, manifests, reps (CODa tuning 5, lab 6, others 3), requeue and QUIET_P90 values: the same as
paper-v1 (eval/scripts/final/run_final.sh unchanged). Run tag S2. Outputs: NAS derived/sins_final_v2/<ds>/, JSONs
eval/results/final_v2/<ds>/. Chain: eval/scripts/final/final_chain_v2.sh.

## Erratum 06/12/2026: declared KITTI profile kitti_tracking_v2pbjgft (sins tag paper-v2-krt = f82f5d4)

| profile | used for | md5 of the generated cfg folder |
|---|---|---|
| kitti_tracking_v2pbjgft | KITTI tracking (replaces kitti_tracking_v2 as the declared KITTI profile) | be11bdd9ffae95492ed474ca843955cb |

- Code: sins kitti-rt-leafjump f82f5d4, tagged **paper-v2-krt** ("paper-v2 + KITTI real-time budget (downsample_threshold 20000,
  leaf jump, flat ground grid), KITTI profile only; every other profile unchanged"). The diff from paper-v2 220a266 touches
  only include/sins/ground_grid.hpp and src/preprocessing_node.cpp, behind default-off switches.
- Identity check (jo_sim c959bfe7, eval/results/kitti_rt_probe/identity_check.md): with every new switch off, f82f5d4 computes
  the same output as paper-v2 (GroundGrid bitwise identical on 600 CODa scans, radius 25 m and 45 m). So CODa, DOALS, JRDB and
  lab keep their paper-v2 profiles and results; kitti_tracking_v2 still hashes to 64a6c8ca... (rechecked 06/12).
- Exact diff of the generated cfg vs kitti_tracking_v2 (preprocessing.yaml, preprocessing_node; nothing else):
  downsample_threshold 30000 -> 20000; downsample_leaf_jump true; ground_grid_flat_cells true; preproc_pass_timing true (log
  only, as in the laptop probe). Overrides chain eval/configs/sins/kitti_tracking_v2pb -> v2pbj -> v2pbjt -> v2pbjgft.
  Generated copy: eval/results/final_v2/cfg/kitti_tracking_v2pbjgft/.
- User decisions: 02/12 adopted for KITTI by the latency rule (switch on only where the paper-v2 profile is not real time on
  the latency machine: on the laptop, KITTI only, 15/21 runs p90 > 100 ms -> 0/21 with v2pbjgft); 05/12 (laptop session) 3 reps
  on the lab and unsealed as the declared KITTI profile; 06/12 OK for the runs in the lab session.
- Runs: tag KRT, 3 reps x 21 seqs, run_final.sh harness unchanged (eval/scripts/final/chain_krt.sh). Outputs NAS
  derived/sins_final_v2/kitti_rt/, JSONs eval/results/final_v2/kitti_rt/. The S2 KITTI results (kitti_tracking_v2) are kept.
