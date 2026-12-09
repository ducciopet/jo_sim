# V5: offline 2D-confirmation publication gate on the KITTI KRT runs (Dell, 9/12)

Existing runs only (KRT, 3 reps x 21 seq), yolo2d_kitti boxes, rule fixed before looking (see eval/analysis/kitti_gate2d.py). Pooled over the 21 sequences per rep, mean (min..max) of the 3 reps.

## 1) e3 pooled, level full

| range | variant | MOTA | FP | FN | IDSW | precision | recall | per rep MOTA |
|---|---|---|---|---|---|---|---|---|
| 40 m | ungated (control) | -6.3 (-7.3..-5.8) | 14252 | 16561 | 521 | 47.5 | 43.8 | -7.3 / -5.8 / -5.9 |
| 40 m | gate A: current + previous 3 frames | -4.5 (-5.3..-3.9) | 13462 | 16793 | 521 | 48.5 | 43.0 | -5.3 / -3.9 / -4.1 |
| 40 m | gate B: current frame only (informational) | -3.4 (-4.2..-2.8) | 12960 | 16979 | 514 | 49.1 | 42.4 | -4.2 / -2.8 / -3.0 |
| 25 m | ungated (control) | 10.1 (8.8..10.9) | 9092 | 8261 | 449 | 55.9 | 58.3 | 8.8 / 10.9 / 10.5 |
| 25 m | gate A: current + previous 3 frames | 11.6 (10.4..12.5) | 8666 | 8383 | 448 | 56.8 | 57.6 | 10.4 / 12.5 / 11.9 |
| 25 m | gate B: current frame only (informational) | 12.2 (11.0..13.2) | 8424 | 8504 | 443 | 57.3 | 57.0 | 11.0 / 13.2 / 12.5 |
| 20 m | ungated (control) | 20.7 (19.3..21.8) | 6431 | 4802 | 373 | 60.5 | 67.2 | 19.3 / 21.8 / 21.1 |
| 20 m | gate A: current + previous 3 frames | 22.6 (21.2..23.8) | 6128 | 4835 | 373 | 61.5 | 67.0 | 21.2 / 23.8 / 22.8 |
| 20 m | gate B: current frame only (informational) | 23.2 (21.8..24.5) | 5971 | 4904 | 371 | 62.0 | 66.5 | 21.8 / 24.5 / 23.3 |

Delta MOTA vs control (full): 40 m A +1.89 / B +2.99; 25 m A +1.54 / B +2.18; 20 m A +1.84 / B +2.46

## 1) e3 pooled, level merged

| range | variant | MOTA | FP | FN | IDSW | precision | recall | per rep MOTA |
|---|---|---|---|---|---|---|---|---|
| 40 m | ungated (control) | -6.3 (-7.3..-5.8) | 14252 | 16561 | 521 | 47.5 | 43.8 | -7.3 / -5.8 / -5.9 |
| 40 m | gate A: current + previous 3 frames | -4.5 (-5.3..-3.9) | 13462 | 16793 | 521 | 48.5 | 43.0 | -5.3 / -3.9 / -4.1 |
| 40 m | gate B: current frame only (informational) | -3.4 (-4.2..-2.8) | 12960 | 16979 | 514 | 49.1 | 42.4 | -4.2 / -2.8 / -3.0 |
| 25 m | ungated (control) | 10.1 (8.8..10.9) | 9092 | 8261 | 449 | 55.9 | 58.3 | 8.8 / 10.9 / 10.5 |
| 25 m | gate A: current + previous 3 frames | 11.6 (10.4..12.5) | 8666 | 8383 | 448 | 56.8 | 57.6 | 10.4 / 12.5 / 11.9 |
| 25 m | gate B: current frame only (informational) | 12.2 (11.0..13.2) | 8424 | 8504 | 443 | 57.3 | 57.0 | 11.0 / 13.2 / 12.5 |
| 20 m | ungated (control) | 20.7 (19.3..21.8) | 6431 | 4802 | 373 | 60.5 | 67.2 | 19.3 / 21.8 / 21.1 |
| 20 m | gate A: current + previous 3 frames | 22.6 (21.2..23.8) | 6128 | 4835 | 373 | 61.5 | 67.0 | 21.2 / 23.8 / 22.8 |
| 20 m | gate B: current frame only (informational) | 23.2 (21.8..24.5) | 5971 | 4904 | 371 | 62.0 | 66.5 | 21.8 / 24.5 / 23.3 |

Delta MOTA vs control (merged): 40 m A +1.89 / B +2.99; 25 m A +1.54 / B +2.18; 20 m A +1.84 / B +2.46

## 1b) per-sequence MOTA at 40 m (mean over 3 reps, full level): control, gate A (delta), gate B (delta)

| seq | control | A | delta A | B | delta B |
|---|---|---|---|---|---|
| 0000 | -25.5 | -20.4 | +5.1 | -17.0 | +8.5 |
| 0001 | 15.5 | 16.3 | +0.7 | 16.9 | +1.3 |
| 0002 | 3.4 | 17.2 | +13.8 | 18.0 | +14.5 |
| 0003 | -88.0 | -85.2 | +2.8 | -85.2 | +2.8 |
| 0004 | -20.6 | -18.5 | +2.1 | -17.6 | +3.0 |
| 0005 | -31.9 | -42.2 | -10.3 | -42.4 | -10.5 |
| 0006 | -28.7 | -28.7 | +0.0 | -29.0 | -0.3 |
| 0007 | -1.4 | 1.3 | +2.6 | 1.8 | +3.2 |
| 0008 | -80.5 | -70.2 | +10.3 | -67.1 | +13.4 |
| 0009 | -6.4 | -5.4 | +1.0 | -3.9 | +2.5 |
| 0010 | -58.3 | -58.4 | -0.1 | -58.4 | -0.1 |
| 0011 | -30.5 | -30.0 | +0.6 | -28.3 | +2.2 |
| 0012 | -13.5 | -39.4 | -26.0 | -39.4 | -26.0 |
| 0013 | -41.2 | -29.4 | +11.8 | -18.4 | +22.8 |
| 0014 | 1.6 | -0.9 | -2.5 | -1.1 | -2.7 |
| 0015 | 39.9 | 35.5 | -4.4 | 34.3 | -5.6 |
| 0016 | 30.0 | 30.0 | +0.0 | 29.7 | -0.2 |
| 0017 | -100.6 | -92.1 | +8.5 | -89.1 | +11.5 |
| 0018 | -51.0 | -44.9 | +6.1 | -43.9 | +7.1 |
| 0019 | 15.2 | 18.2 | +3.0 | 19.7 | +4.4 |
| 0020 | -29.1 | -28.3 | +0.8 | -28.0 | +1.1 |

Sequences improved by gate A: 14/21, worsened 5/21; gate B improved 14/21, worsened 7/21.

## 3) dropped rows at 40 m (e3 row sampling, 21 seq x 3 reps pooled; per rep = /3)

TP rows 38711 (in reliable FOV 36200), FP rows 42757 (in reliable FOV 38394).

| variant | dropped TP | dropped FP | FP dropped by type: never / displaced / left / duplicate / agent_not_scored |
|---|---|---|---|
| A (current + 3 prev) | 697 (1.80% of TP) | 2369 (5.5% of FP) | 1853 of 14416 / 79 of 16463 / 387 of 6377 / 18 of 3208 / 32 of 2293 |
| B (current only) | 1253 (3.24% of TP) | 3876 (9.1% of FP) | 2783 of 14416 / 238 of 16463 / 674 of 6377 / 99 of 3208 / 82 of 2293 |

## 4) share of e3 FP rows in the reliable FOV (upper bound of what this gate can touch)

FP rows in the reliable FOV: 38394 of 42757 = 89.8%; by type: never 12028/14416 (83%); displaced 15810/16463 (96%); left 5868/6377 (92%); duplicate 2895/3208 (90%); agent_not_scored 1793/2293 (78%).
TP rows in the reliable FOV: 36200 of 38711 = 93.5%.

## 2) TrackEval (Kitti2DBox, Car / Pedestrian, 21 seq; Phase A setup via score_kitti_dir.sh)

| variant | rep | car HOTA | car MOTA | ped HOTA | ped MOTA |
|---|---|---|---|---|---|
| ungated (control) | r1 | 25.12 | 12.09 | 32.32 | 4.89 |
| ungated (control) | r2 | 24.89 | 12.35 | 32.3 | 5.0 |
| ungated (control) | r3 | 25.05 | 12.53 | 32.3 | 3.67 |
| gate A: current + previous 3 frames | r1 | 25.21 | 12.88 | 32.35 | 6.23 |
| gate A: current + previous 3 frames | r2 | 24.97 | 13.15 | 32.3 | 6.13 |
| gate A: current + previous 3 frames | r3 | 25.12 | 13.17 | 32.34 | 5.1 |
| gate B: current frame only (informational) | r1 | 25.23 | 13.38 | 32.17 | 7.06 |
| gate B: current frame only (informational) | r2 | 25.0 | 13.68 | 32.14 | 6.76 |
| gate B: current frame only (informational) | r3 | 25.15 | 13.66 | 32.17 | 5.92 |

Means: ungated (control): car HOTA 25.0 MOTA 12.3, ped HOTA 32.3 MOTA 4.5; gate A: current + previous 3 frames: car HOTA 25.1 MOTA 13.1, ped HOTA 32.3 MOTA 5.8; gate B: current frame only (informational): car HOTA 25.1 MOTA 13.6, ped HOTA 32.2 MOTA 6.6


## Reading (Dell, 9/12)
- Controls reproduce the paper numbers exactly: e3 pooled MOTA -6.3 / 10.1 / 20.7 at 40/25/20 m (ungated rows rescored here equal the KRT e3 JSONs row by row), TrackEval car HOTA 25.0, ped HOTA 32.3 (r1/r2/r3 identical to trackeval_official_krt.json).
- Effect of gate A (the rule as specified): MOTA +1.9 at 40 m (-6.3 -> -4.5), +1.5 at 25 m, +1.8 at 20 m; FP -5.5% (14252 -> 13462 per rep at 40 m), FN +232 per rep, IDSW unchanged; precision +1.0, recall -0.8. Gate B (current frame only): +3.0 / +2.2 / +2.5, FP -9.1%, FN +418 per rep. All three reps move in the same direction (A: +2.0 / +1.9 / +1.8 at 40 m). TrackEval: car HOTA 25.0 -> 25.1, ped HOTA unchanged (32.3), car MOTA +0.8, ped MOTA +1.3 (A).
- It is BELOW the +5 MOTA threshold at 40 m. Why: the gate drops only 5.5% of the FP rows (2369 of 42757; B 9.1%) while it also drops 1.8% of the TP rows (697 of 38711; B 3.2%). The FP it removes are mostly 'never' (no annotated agent nearby, 1853) and 'left' (387); it barely touches 'displaced' (79 of 16463) and 'duplicate' (18 of 3208), i.e. the boxes that are on or next to real objects are confirmed by YOLO anyway (the FP are camera-labelled objects: see kitti_failures_5dec.md). Upper bound: 89.8% of the FP rows are in the reliable FOV, so the gate COULD touch nearly all of them, but the 2D confirmation does not discriminate them.
- Per sequence at 40 m gate A improves 14/21, worsens 5/21; biggest gains 0002 +13.8, 0013 +11.8, 0008 +10.3, 0017 +8.5; losses 0012 -26.0 (small sequence with few GT; confirmed rows dropped), 0005 -10.3, 0015 -4.4, 0014 -2.5.
- Not done / limits: gate applied to the published rows before the e3 filters; rows with no camera pose within 60 ms are kept; YOLO boxes of frames with no csv rows count as empty; the same YOLO weights as the SINS KRT runs but the boxes are the offline yolo2d_kitti ones (made for DFM), not the topic recorded online (the KRT runs do not record it). IDSW is the e3 count on the gated rows, tracks are not re-associated.
