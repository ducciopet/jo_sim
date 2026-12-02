# Paper figure drafts (laptop session, 2/12/2026)

- `fig_pipeline_v2.tex`: proposed update of `SINS_paper/figures/pipeline.tex` (fig:pipeline) to paper-v2. Same palette and macros.
  Changes: refinement may absorb fragments (no longer "never enlarge"); one YOLO per camera (stack); leaves = largest 3D-connected group with
  box fallback; fusion does not wait for the cameras (late leaves <= 0.3 s refine the next scan); tracker with Hungarian per component and static anchor;
  GICP extrinsic refinement dashed (lab only: `enable_calibration:=false` in every public-dataset replay); point budget dashed (only where the profile is not real time).
- `fig_sensors.tex`: new figure, sensor setups of the five datasets, top view. Camera FOVs from the intrinsics in the bags
  (D435 depth 88.3 deg, CODa stereo 77.3, ZED 80.2, KITTI cam2 81.4; JRDB 5 cameras = 360). No results in either figure.
- Build: `pdflatex <file>.tex` (standalone); previews `*.png`.

## Version b (lighter, user 2/12: the first draft was too dense)
`fig_pipeline_v2b.tex`: three lanes (geometry every scan, semantics per camera, tracking), title + a few words per stage, no crossing arrows.
Details move to the caption. Proposed caption:
"Overview of SINS. Geometry (blue) runs on every LiDAR scan: the ground is removed with a terrain grid (floor planes indoors), and the
LiDAR and each camera's depth cloud are clustered separately and fused into one box per object, without waiting for the cameras. Semantics
(purple) runs asynchronously, one YOLO instance segmentation per camera: each mask becomes a semantic leaf, the largest 3D-connected group
of its points, which cuts the agent out of the fused object and gives it a class (a leaf that arrives late refines the next scan). The
tracker (green) associates the objects over time with a Kalman filter, reasoning on occlusions along the LiDAR rays, and assigns each track a
motion state: moving (D), still agent (PD) or static (S); the class is kept by the track outside the cameras' view. Optional, not shown:
LiDAR-camera extrinsic refinement (laboratory only) and a point budget where the profile is not real time."

## Version c (2/12, sensor-agnostic inputs; fixes from the paper session sins-paper-5e)
`fig_pipeline_v2c.tex`: cameras K >= 0 optional (dashed), depth per camera from an RGB-D sensor, stereo matching, or the LiDAR scan projected
into a colour-only image; depth clouds enter Preprocessing (ground, voxel) like the LiDAR; motion state = "motion + persistent semantics";
output = 3D boxes with class and velocity, then D/PD/S; note "K = 0, LiDAR only: no class, PD only after motion".
Paper session recommendation: this replaces figures/pipeline.tex; fig_sensors is dropped and its unique number (share of the horizon seen by
the cameras: lab 24%, CODa 21-22%, KITTI 23%, JRDB 100%, DOALS 0) becomes a column of tab:sensors. Caption: add velocity and the projected-scan depth.

Corrections from the lab session (checked on sins paper-v2 code, 2/12), applied to version c:
- fusion: CORRECTED after checking the cfgs (2/12): 0.12 s is only the code default. paper-v1 profiles: fusion_timeout_sec 0.05 (wait for the
  depth clouds of cameras whose median delay <= 0.05 s; leaves never waited for, late leaves <= 0.3 s join the next scan); paper-v2 profiles
  (all 6): fusion_timeout_sec 0.0 = no wait at all. So "the fusion does not wait for the cameras" is right for v2;
- preprocessing: terrain grid outdoors, floor planes in the lab (static_structures_node);
- leaves: beyond the depth range the LiDAR points of the latest scan feed the leaf (yolo_leaf_lidar_beyond_depth, lab/CODa/KITTI);
- LiDAR only: no leaves, no cut-out of over-merged clusters, no class; PD only for a track published dynamic >= 20 ticks (~2 s) that then stops.
Caption v2 (proposed): "Overview of SINS. Geometry (blue) runs on every LiDAR scan: the LiDAR and each camera's depth cloud are cropped,
voxelised and freed from the ground (terrain grid; floor planes indoors), clustered separately and fused into one box per object. Semantics
(purple) runs per camera, one YOLO instance segmentation each: a mask becomes a semantic leaf, the largest 3D-connected group of its depth
points, or of the LiDAR points beyond the depth range, which cuts the agent out of the fused object and labels it. The fusion does not wait for
the cameras: a scan is fused with the depth clouds already received, and a late leaf refines the next scan. A camera's depth comes
from an RGB-D sensor, from stereo matching, or, for a colour-only camera, from the LiDAR scan projected into the image; with no camera the
semantic lane is skipped. The tracker (green) associates the objects with a Kalman filter, reasoning on occlusions along the LiDAR rays, and
the motion-state cascade combines the track's motion with its persistent semantic evidence. Output: 3D boxes with class and velocity, in
state moving (D), still agent (PD) or static (S)."

## fig_sensors_bev (2/12, user: "sopra immagini reali prese dai dataset visti dall'alto")
`make_fig_sensors_bev.py` -> `fig_sensors_bev.pdf/.png`: one real LiDAR scan per dataset from above, robot frame (forward = up). Points a camera
sees are coloured with that camera's image pixel (nearest frame); the rest light grey (LiDAR only). Camera poses from each bag's /tf_static,
intrinsics from camera_info; coverage = union of the camera FOVs: lab 25% (D435 colour 90 deg), CODa 23% (stereo + ZED overlap), KITTI 23%,
JRDB 100%, DOALS LiDAR only. Raw sensor data only (no GT, no SINS output). Frames: lab 1950 at 30%, CODa 0_w1 at 50%, KITTI 0001 at 40%,
JRDB tressider2 at 50% (people near the robot; was clark0), DOALS hauptgebaeude_1 at 50%. Build: `LABF=0.3 python3 make_fig_sensors_bev.py fig_sensors_bev.pdf` (NAS mounted).
Revision 2/12 after the paper session's 190 mm check: pipeline compact (~204 mm natural width, footnotesize subtitles >= 7 pt at 190 mm, notes under
the lanes, "+ odometry" above LiDAR); BEV: camera points larger and saturated (x1.6), grey points smaller, wedge outline only, scale bar bottom right,
coverage as an orange subtitle line, one-line legend under the panels, JRDB frame tressider2 (people around the robot).
