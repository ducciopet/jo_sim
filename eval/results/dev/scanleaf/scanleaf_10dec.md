# Scan leaf (V7), laptop smoke 10/12/2026, CODa 10_w1, one run per arm (sins v4-scanleaf 66b9680)

1. **What changed (all switches default off).**
   - preprocessing `yolo_scan_leaf`: the leaves come from the scan's own LiDAR points projected into the mask of the image nearest the scan, published with the scan stamp. Includes camera pose at image time, skew + plumb_bob, ByteTrack-velocity compensation, and an `edge` flag.
   - detector `fusion_leaf_wait_sec`: waits only for the own-scan leaves. `fusion_edge_leaves_class_only`: a border leaf gives its class but never cuts.
   - YOLO `outputs_only`: detections and mask are published first, with no annotated image.
   - per-camera `image_time_offset`.
   - detector `yolo_refine_footprint_cut`.
2. **Before (paper-v2).** The leaf fused with a scan is about 100 ms old ("scan - leaf stamp median 100 ms"), so 657 of about 1000 leaves gave only their class.
3. **Timing.**
   - With the scan leaf, every fused leaf has the scan's own stamp (median 0 ms).
   - Without `outputs_only`, YOLO published 40-50 ms after the image, and stereo own-scan leaves were found for only 40-64% of scans. With it: 93-97%.
   - Front ZED (9 Hz, irregular): 66-89% of scans have an image within 60 ms.
   - The detector waits a median of 20 ms (p90 35).
   - Tracks are published +25 ms later than B0. That figure comes from bag record times quantised to 25 ms; it must be re-measured with the latency protocol.
4. **CODa stereo timing error.**
   - LiDAR-on-image overlays: the stereo frame stamped like scan i shows the scene of scan i+1. Static truck/cart points are about 15 px off at offset 0 and aligned on the previous frame (stereo_person_img*.png).
   - The front ZED is aligned (front_person_img-12ms.png).
   - Cause: `coda_stereo_bag.py` stamps frame i with scan i.
   - Handled by `stereo_camera.image_time_offset: 0.1`. Paper-v2 used late (-100 ms) stereo leaves, which by chance pointed at the right image.
5. **Smoke results (single runs; 10_w1 MOTA swings ±10 between runs on FP alone; n = 51 in-FOV person rows): direction only, no decision.**

| arm | MOTA | FP | FN | IDSW | F1 D | F1 PD | person in-FOV fragmented | vehicle in-FOV fragmented / one good |
|---|---|---|---|---|---|---|---|---|
| B0 coda_v2sf | -7.9 | 432 | 165 | 18 | 87.8 | 71.6 | 5.9 | 76.0 / 23.6 |
| SL scan leaf | -6.3 | 403 | 187 | 16 | 90.1 | 59.6 | 23.5 | 74.9 / 23.3 |
| SLO + stereo offset | -11.4 | 459 | 156 | 20 | 90.9 | 71.7 | 27.4 | 68.4 / 30.6 |
| SLF + footprint cut | -18.9 | 482 | 182 | 14 | 89.9 | 62.1 | 17.6 | 72.4 / 25.1 |

6. **Person splits.** An on-time leaf now cuts the cluster. The upper body is classed and the legs/lower part (outside the mask) become a second box, while B0's late leaves only labelled. The footprint cut reduces this, but it is not gone.
7. **Next.** A/B x3 on 9 CODa dev windows (Dell, needs the user's OK there), arms B0 / SLO / SLF, detection gate + e3 rule. The laptop disk is full (3.7 GB free), so dev windows cannot be staged here.
