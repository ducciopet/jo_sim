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
