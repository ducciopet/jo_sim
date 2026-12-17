# ForeLab runs (phase 2): run on the LOQ (moved from punk 17/12) (LOQ - SINS, 17/12/2026)

**User OK (LOQ session, 17/12/2026, verbatim):** "Quando hai tutto pronto inizia a fare le run senza aspettare il mio ok."
Scope: SINS (paper-v2 build) and EVERY compared method of the paper on the two ForeLab sequences, scoring for
tab:res-forelab, the D/PD-in/out-FOV text, tab:res-map. NOT covered: latency runs, SINS method changes, any tuning.
**Runs on the LOQ** (user 17/12: all accuracy evaluations and latency on the LOQ; punk does SINS development). Earlier user decisions: ForeLab is the lab experiment
of the paper, all compared methods are evaluated on it (17/12); robot odometry = mocap pose of Jo, the same for all.

## Data (NAS datasets_SINS/derived/forelab/)
| seq | robot bag (ROS2 mcap, 621 s) | mocap (ROS2 db3, PoseStamped per body) | odom (made 17/12) |
|---|---|---|---|
| still robot | 2026-12-15_15-07-27_crosslab_duccio-petreni/bags/20261215_142005_moving_agents_steady_robot | datasets_SINS/forelab/20261215/mocap_qualisys/moving_agents_steady_robot_20261215_151943 | prepared/odom_forelab_steady |
| moving robot | 2026-12-15_15-33-56_crosslab_duccio-petreni/bags/20261215_143748_moving_agents_moving_robot | .../mocap_qualisys/moving_agents_moving_robot_20261215_153744 | prepared/odom_forelab_moving |

Robot bag topics (checked 17/12): /velodyne_points (VLP-16, 6153 scans, 10 Hz), /velodyne_packets, /scan,
/front_camera/camera/color/image_raw/compressed (~30 Hz) + color/camera_info,
/front_camera/camera/aligned_depth_to_color/image_raw/compressedDepth (~21 Hz) + its camera_info,
/front_camera/camera/depth/image_rect_raw/compressedDepth, infra1/2 compressed, back_camera/... likewise,
/imu/data (Xsens 400 Hz), /tf_static (URDF; base_link -> velodyne [0.03 0.029 0.652], front_camera_link [0.336 0.014 0.278]),
/robot_description. /gnss and /nmea exist (indoor GNSS): never copy them into shared outputs.
**No /tf and no odometry in the robot bag**: play it together with prepared/odom_<seq> (/odometry/filtered + /tf
odom -> base_link, 40 Hz, robot clock). Images are COMPRESSED only (May lab had raw): use compressed /
compressedDepth transport for SINS (front camera only, like the May lab and the paper's "1 RGB-D") and decompress for
the ROS1 baselines that need raw images.

Odometry/GT provenance (eval/datasets/forelab_prepare.py, outputs prepared/forelab_<seq>_prepare.json):
- clock offset mocap - robot = +0.010 s (Xsens gyro z vs mocap yaw rate, corr 0.999, moving seq; reused for still);
- Jo body yaw vs robot forward = -0.017 rad; translation 0 (unobservable, as May lab);
- overlap moving 619.5 s (6142 scans); still: see its prepare.json.
- 5 people = helmets Casco_{Avellino,Doria,Lucchese,Maggica,Pisa}; Jo = robot.

## Methods (rows of tab:res-forelab; same configs as the May lab / finals, no retuning)
SINS (paper-v2 220a266, lab profile of run_final.sh, front camera), CP+ST, UniMT+ST, EagerMOT, EMMC, DFM, Dynablox,
M-detector, LV-DOT, Xu (with and without YOLO). Use the May-lab runners (crossdomain/scripts run_cross_st.sh /
run_cross_emmc_dfm.sh, baselines lab_laptop runs for Dynablox/M-detector/LV-DOT, xu_eval, UniMT runner) with the
ForeLab inputs. If a method cannot run on ForeLab, record "skipped (reason)" for the 05 tab:baselines Data column.
Reps: SINS 3 like the lab finals (run_final.sh REPS); deterministic baselines 1 (ST 1 + note, as in the finals).

## Scoring (same rules as the May lab, eval/run_own_eval.py, extended 17/12 in 49242c00)
```
python3 eval/run_own_eval.py --runs <runs dir: <method>_<YYYYmmdd_HHMMSS>> --mocap <dir holding the two mocap folders> \
  --mocap-format posestamped --person-prefix Casco_ --robot-body Jo --annotated-classes person \
  --dyn-speed 0.3 0.2 0.4 --out eval/results/forelab/mocap
```
seq keys: 20261215_151943 (still), 20261215_153744 (moving): name runs <method>_20261215_151943 etc.
Baselines: map their outputs with SINS's alignment, as lab_baselines_final.py did for the May lab.
GT frames where any helmet has a mocap dropout > 0.3 s are skipped for all methods (May-lab rule): 13% (moving) and
16% (still) of frames. Deliver per method: MOTA, IDF1, D F1, PD F1, Found, False D/min (tab:res-forelab), D/PD in/out
of the front-camera FOV (prepared/forelab_<seq>_gt.csv has in_fov per person and 0.1 s), identity across stops.
Map experiment (tab:res-map: none / Dynablox / LV-DOT / SINS D / SINS D+PD): as the A8 GLIM protocol, if feasible.
