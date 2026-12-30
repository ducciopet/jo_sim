# CODa and JRDB scores for the paper (30/12/2026, LOQ)

User decisions of 30/12: (1) every method on CODa and JRDB is scored at the annotated scans (`--grid scans`, see ../grid_scans_30dec);
(2) LV-DOT on the 9 unseen windows is rerun on the LOQ at 30 Hz and replaces the lab PC runs. Replaces frontcal_30dec and rescore_23dec_final for these tables.

| file | content |
|---|---|
| tables_views.{txt,json}, ablation_views.json | every table (e4), all views, splits and states; ForeLab copied, unchanged |
| paper_now_vs_final.txt | frontcal_30dec (numbers now in the paper) -> final. Its label "scans" also holds the new LV-DOT runs in the unseen tables |
| lvdot_unseen_rate.txt | LV-DOT unseen, both at the scans: lab PC (coda_v3) against LOQ (coda_v4_loq): rate, MOTA per repetition |

LV-DOT, 27 runs, 27 valid at the first attempt: LOQ (RTX 4060 laptop), 30.1-30.4 Hz, against 13.9-23.1 Hz (mean 17.4) on the lab PC. The method assumes a step of 0.033 s.
At the scans, all agents: MOTA -0.9 with both; recall 8.9 -> 10.1; identity switches 1873 -> 2131. Sequences 11/12 already come from 30 Hz runs of the LOQ (frontcal_30dec).
Only the LV-DOT unseen keys differ from ../grid_scans_30dec (checked key by key; ablation identical). MOTA of SINS, EMMC, EagerMOT, CP+ST, LV-DOT (unseen, all agents) also recomputed from the scored files.
Not affected by the grid, values stay: velocity, persistence and exits, per class, DOALS, ForeLab.

Scores: Kingston `derived/rescore_30dec_final`. Runs: `derived/baselines_ext/lvdot/coda_v4_loq`. Scripts: run_lvdot_frontcal_loq.sh (UNSEEN=1), rescore_grid.py, rescore_lvdot_unseen.py, tables_views.py, grid_compare.py.
