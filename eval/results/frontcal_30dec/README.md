# CODa with the corrected front camera (30/12/2026, LOQ)

Windows of sequences 0, 10, 11, 12 only. Sequences 2, 3, 16, 18 have no front camera; tab:res-coda, tab:res-states, JRDB and ForeLab are equal to rescore_23dec_final, key by key.

| file | content |
|---|---|
| tables_views.txt / .json | every table, new values (exposed 11/12, development 0/10/16) |
| ablation_views.json | ablation, three rules, splits; Z = ZED alone, T = stereo alone (`seq0_10`) |
| ablation_extra.json | F1 of D / PD per arm, survival after an exit; key `old` reproduces the numbers printed in the paper |
| velocity/ | velocity, splits dev and 1112 |
| sins_control.txt | old calibration on this PC against the November finals |
| lvdot_rate_control.txt | LV-DOT: lab PC / this PC, old / new calibration |

Runs: Kingston `derived/sins_frontcal_30dec` (235 valid; 6 attempts repeated because the stereo cloud never reached the detector), `derived/baselines_frontcal_30dec`.
Scores: `derived/rescore_30dec_frontcal`. Scripts: rescore_frontcal.py, tables_views.py, frontcal_overlay.py + event_views.py (velocity), frontcal_extra.py, lvdot_rate_control.py.

Checks: LiDAR-only methods, all agents: 124 files, 0 changed. The three trackers reproduce the archived outputs with the old inputs.
Control rule (fixed before the scores): sequence 0 w1 and 10 w4 inside the November range; 12 w1 outside, one repetition better (375 errors, range 426-453).

Not corrected: the age of the front images (11-174 ms).
LV-DOT assumes a step of 0.033 s. The archived CODa runs (coda_v3, lab PC, also the unseen windows) ran at 10-23 Hz; here at 30 Hz. On 11/12 the rate alone moves its MOTA by 0.3 points (all agents).
