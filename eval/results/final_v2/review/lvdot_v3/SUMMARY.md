# LV-DOT CODa rerun with faithful input (D8, lab 11/12, scored 14/12 on the laptop: eval/scripts/analysis/score_lvdot_d8.sh)
Input fixes vs coda_v2 (paper rows dropped): odometry z set to 0 (LV-DOT crops 0.2-2.0 m in absolute odom z; CODa odom z 14.9-15.6 m on 2_w3), colour topic /front_camera/camera/color/image_raw. Same scoring flags as coda_v2 (topic /onboard_detector/dynamic_bboxes). 3 reps.
Declare: runs under foreign load on the lab (output ~15 Hz vs ~30 Hz); upstream YOLO squashes to 352x352 (yolo11n) -> few person boxes on CODa (2_w3: 52 of 1114 messages non-empty).

| view | CODa unseen (9 windows) MOTA | recall | IDSW | exposed 11/12 MOTA |
|---|---|---|---|---|
| e3 | -4.3 | 11.8 | 1809 | -2.7 |
| pdprev | -3.3 | 9.4 | 1859 | -2.1 |
| all360 | -3.0 | 8.6 | 1862 | -1.9 |
e3 unseen without IDSW (LV-DOT ids are not persistent through lvdot_adapter: new id per box per frame, spurious): MOTA 7.2, precision 72.1, TP 1856, FP 717 (per rep).
Before the fix (coda_v2): recall 0.0, MOTA -0.1. Per-window JSONs: e3/ pdprev/ all360/ state/ state_raw/ LVDOTV3F{,2,3}_coda<w>.json.
