# Ground height map that cannot step down (22/12, offline, CODa dev)
Question: why do 172 moving pedestrians out of view (PS2 rep 1, all 9 dev windows) have no detection within 1 m?

- lost_stage.py: raw LiDAR scan at each of the 172 rows, imitation of the crop / voxel / DBSCAN / size steps, using the
  ANNOTATED feet as the ground. 46 rows should give a cluster but the real ground map is > 0.4 m above the feet;
  52 have only ground-level points in the annotated box; 17 have < 8 raw points; 21 a box < 0.02 m3 (minimum);
  18 too few points after voxel / too sparse; 18 should be detected and are not explained.
- grid_vs_feet.cpp: the real ground_grid.hpp (sins f4c4933) on the recorded scans, compared with the annotated feet.
  NOT the full node: the camera points are missing. `0 0` = original, checked identical output.
- Cause (profile_line.cpp, 16_w1 agent 24): returns below prediction - tol are discarded, so after a downward step
  (0.7-1.0 m here) the map keeps the upper level for metres and the crop removes the legs.
- step_down.patch: a lower surface seen by >= N of the 3x3 cells (and >= M returns) is taken as ground.
  Two settings tried, 3/6 and 5/10; feet > 0.4 m under the map on 16_w1: 18.8% -> 6.7% / 7.7%. 10_w2 already has the map
  > 0.3 m BELOW the feet for 18.2% of rows; 3/6 makes it 19.7%, 5/10 17.4%. Numbers: results.txt.
Scripts read /scr (a scratch folder) and the local derived/coda_windows. Effect on MOTA: NOT measured, needs runs.
