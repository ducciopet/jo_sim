# A3 velocity on CODa (Dell D7 item 1, 5/12; Dell eval/results/final_v2/dell_5dec/velocity/, NAS derived/final_v2_dell_5dec/, script velocity_coda_dell.py with velocity_eval.py 3fd00dfe unchanged)
GT velocity = centred +-0.5 s; moving = GT speed >= 0.3 m/s; heading for GT speed >= 0.5; matching e3 (<= 1 m, Hungarian, <= 0.15 s, D/PD).
matched = share of GT-moving rows matched; with_vel = matched with a predicted velocity; spurious = share of GT-still rows with predicted speed >= 0.3.
No baseline publishes a velocity: baselines are 'derived' (from track positions) only; SINS own (Kalman) and derived.

| split | method | matched / with_vel | speed err median / p90 [m/s] | heading median / p90 [deg] | spurious |
|---|---|---|---|---|---|
| dev | SINS own | .833 | .092 / .262 | 3.6 / 11.0 | .221 |
| dev | SINS derived | .833 / .788 | .114 / .342 | 4.5 / 14.3 | .308 |
| dev | EMMC | .955 / .923 | .104 / .326 | 4.0 / 14.6 | .465 |
| dev | CP zero-shot 10sc | .747 / .719 | .114 / .391 | 4.8 / 17.1 | .239 |
| dev | Dynablox | .800 / .755 | .164 / .524 | 6.7 / 24.1 | .245 |
| dev | M-detector | .779 / 0 | - | - | - |
| 11/12 | SINS own | .582 | .103 / .312 | 3.9 / 13.3 | .289 |
| 11/12 | SINS derived | .582 / .544 | .131 / .376 | 5.0 / 16.5 | .365 |
| 11/12 | EMMC | .920 / .851 | .140 / .603 | 4.4 / 18.5 | .412 |
| 11/12 | CP zero-shot 10sc | .789 / .735 | .155 / .796 | 4.7 / 19.7 | .458 |
| 11/12 | Dynablox | .656 / .611 | .199 / 13.19 | 7.6 / 62.1 | .438 |
| unseen | SINS own | .688 | .101 / .284 | 4.0 / 13.9 | .247 |
| unseen | SINS derived | .688 / .639 | .133 / .375 | 5.2 / 18.0 | .327 |
| unseen | EagerMOT 1cam | .844 / .805 | .119 / .356 | 4.9 / 20.3 | .497 |
| unseen | EMMC | .907 / .862 | .123 / .382 | 4.6 / 19.6 | .530 |
| unseen | DeepFusionMOT | .260 / .241 | .097 / .272 | 4.1 / 15.8 | .452 |
| unseen | CP(CODa)+SimpleTrack | .921 / .880 | .106 / .328 | 4.1 / 16.4 | .337 |
| unseen | CP zero-shot 10sc | .778 / .740 | .131 / .427 | 5.0 / 18.7 | .372 |
| unseen | CP zero-shot 1sc | .430 / .400 | .154 / .962 | 5.4 / 24.4 | .407 |
| unseen | Dynablox | .737 / .687 | .189 / .789 | 7.7 / 40.1 | .378 |
| unseen | M-detector | .654 / 0 | - | - | - |
| unseen | LV-DOT | .001 | - | - | - |
Caveats: baselines on dev/11-12 single-rep (Dynablox/M-detector 3); EM/DFM/CP+ST dev/11-12 outputs are laptop-only; matched shares not comparable across methods (each publishes a different track set).
