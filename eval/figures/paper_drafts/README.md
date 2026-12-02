# Paper figure drafts (laptop session, 2/12/2026)

- `fig_pipeline_v2.tex`: proposed update of `SINS_paper/figures/pipeline.tex` (fig:pipeline) to paper-v2. Same palette and macros.
  Changes: refinement may absorb fragments (no longer "never enlarge"); one YOLO per camera (stack); leaves = largest 3D-connected group with
  box fallback; fusion does not wait for the cameras (late leaves <= 0.3 s refine the next scan); tracker with Hungarian per component and static anchor;
  GICP extrinsic refinement dashed (lab only: `enable_calibration:=false` in every public-dataset replay); point budget dashed (only where the profile is not real time).
- `fig_sensors.tex`: new figure, sensor setups of the five datasets, top view. Camera FOVs from the intrinsics in the bags
  (D435 depth 88.3 deg, CODa stereo 77.3, ZED 80.2, KITTI cam2 81.4; JRDB 5 cameras = 360). No results in either figure.
- Build: `pdflatex <file>.tex` (standalone); previews `*.png`.
