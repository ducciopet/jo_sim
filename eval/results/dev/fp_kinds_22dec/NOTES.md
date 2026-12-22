# False positives of PS2 (pair split v2) on the CODa dev windows, 22/12 (no new runs)
Source: eval/scripts/analysis/fp_kinds.py -> rows.csv.gz, summary.txt; e4, 5 reps, FP counts equal to the scored JSONs in all 90 runs.
Shape table and place checks: shape.py, render.py (working scripts, scratch paths). Camera check of 8 places by eye (places_LOCAL.jpg, not tracked: CODa images).
- 1249 FP per rep. No annotation centre within 2.5 m: 732 (G0 815). Duplicates of a tracked agent: 68 (G0 53). Displaced: 176 (G0 162).
- 328 per rep come from 12 fixed places, still, present in >= 4 of 5 reps, mostly with a YOLO class.
- Poles with a class leaked from the object beside/behind them: sign pole 'truck' 10_w1 (-57.1, 132.7) 41/rep; sign pole 'bicycle' beside scooters 16_w1 (58.5, 88.0) 81/rep (the one the exit-class heir prolonged).
- Parked pickup 10_w1 (-58.9, 143.1) 89/rep: annotated and present. Only its rear is seen (box 1.96 x 0.57 m), centre > 2.5 m from the annotated 6.6 m box: one FP and one FN per frame.
- Trailer w1 (-25.1, 33.4) 33/rep: real object, no annotation.
- Offline estimate, still vehicle/bicycle track with L < 0.7 m, W < 0.3 m, h/L > 2: 116 FP and 3.6 TP per rep. 112 of the 116 are in 2 windows (essentially the 2 poles), so the gain may not generalise.
