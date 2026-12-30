# Scoring grid of CODa: fixed (every published number) against the annotated scans (30/12/2026, LOQ)

Measurement only: **no paper number changed; the decision is the user's.** CPU re-scoring of stored outputs, no new runs.

Fault: `coda_eval` samples at 10 Hz from the first annotated scan. The grid falls fractions of a ms before the scans, so it takes the output of the scan before (~98 ms old).
`--grid scans` (ea59e3932) scores the annotated scans themselves.

| file | content |
|---|---|
| fixed_vs_scans.txt | every table, state table and ablation, fixed -> scans, with the changes of ranking and of "CI excludes zero" |
| tables_views.*, ablation_views.json | the scans side alone (fixed side: ../frontcal_30dec) |
| output_age.txt | CODa: age of the output used by each grid, per window and method (one or two repetitions each) |
| output_age_jrdb_forelab.txt | the same for JRDB and ForeLab (M-detector: spacing only) |

Checks
1. `--grid fixed` with the current code: 5249 of 5249 CODa and JRDB files equal to the stored metrics.
2. Share of grid frames more than 50 ms after the output used: 1% (10_w5) to 100% (2_w3, 11_w1); unseen windows 55-100%, mean 89%, the same for all methods run once per scan.
3. With `scans`, that share is 0-2% for SINS and the trackers, at most 8% for Dynablox and M-detector (scans they skipped). LV-DOT publishes on its own timer: unchanged by the grid.
4. Others: velocity, persistence / exits, per class and DOALS take the output nearest to the annotated stamp: no fault. `pd_on_moving_e4.py` uses the fixed grid (not redone).
   JRDB: 15 Hz annotations under a 10 Hz grid, output 17-33 ms old at the median for SINS; re-scored (MOTA +0.4 SINS, +0.5 CP+ST).
   ForeLab: ground truth resampled at exactly 10 Hz, equal to the grid; `scans` cannot change the output used. Its instants are not the LiDAR scans', so the outputs are 0-100 ms old there; copied, not re-scored.

Scripts: rescore_grid.py, tables_views.py, grid_compare.py, grid_output_age.py, grid_output_age_jrdb_forelab.py. Scores: Kingston `derived/rescore_30dec_gridscans`, control `derived/rescore_30dec_gridfixed_control`.
