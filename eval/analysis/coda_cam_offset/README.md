# CODa camera-to-LiDAR time offset (10/12/2026)

`offset_measure.py` measures the offset; `yolo_boxes.py` runs in the container and produces the YOLO boxes; per-window curves are in `results/`.

**Method.** Hypothesis: an image stamped s shows the scene at s + c.
- For c in -0.8..+0.8 s, the CODa ground-truth agents are interpolated at s + c and projected into the image with the robot pose at s + c.
- They are compared with the YOLO boxes of that image (mean best IoU per agent).
- The offset is the c with the highest mean IoU over the moving agents (> 0.5 m/s).

**Results (score.log).**

| camera | sequences | offset |
|---|---|---|
| front ZED (seq 10, 11, 12) | all | -0.12..+0.02 s, i.e. aligned within about one frame |
| stereo | seq 10 (10_w1..w5) | +0.32..+0.50 s |
| stereo | seq 11, 12, 16, 2, 3, 18 | about 0, within ±0.2 s |

- The front ZED curve is nearly flat: IoU gains of +0.00..+0.03.
- On seq 10 stereo the gain is large: IoU 0.22-0.47 -> 0.37-0.56.
- 11_w2 front (-0.76) and 12_w1 front (-0.34) are on flat curves and not meaningful.

**Open.**
- Seq 0 (w1-w3) and 2_w1 gave 0 scored pairs: only 1 image extracted, so the GT and odometry frames or stamps probably disagree on seq 0. To be checked; the NAS was down at the time.
- The teaser uses 12_w3 with the front offset -0.1 s.
- The online estimator's +0.35 on 10_w1 stereo matches this measurement. The fixed 0.1 that V7 used was right for most sequences but wrong for seq 10.
