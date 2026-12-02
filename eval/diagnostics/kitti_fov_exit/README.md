# Parked cars on KITTI: why the SINS track is lost after the car leaves the camera FOV (2/12/2026, laptop)

Data: the 21 paper-v2 KITTI laptop runs (bags with tracks, detections and odometry) and 3 replays (0001, 0009, 0011) with `track_debug_lifecycle` (profile kitti_tracking_v2dbg, log only). Scripts: eval/analysis/kitti_fov_exit/. No GT used (KITTI labels exist only inside the image).

**Parked car** = a track that had class car/truck and whose centre moved less than 2.5 m over its life. **Exit** = its position leaves cam2's ±40.7° FOV. Observation is censored at the sequence end or at 40 m.

- 256 parked-car tracks reach a FOV exit; 78 of them were already gone before the exit.
- Of the 178 alive at the exit, 143 (80%) are lost before the censor.
  - Median survival after the exit is 1.9 s (quartiles 0.8 / 3.3) when 5.4 s were available.
  - 1.9 s is about max_missed_classified = 21 ticks (2.1 s): after the exit the track is almost never matched again and coasts until it is deleted.
- **It is not a lack of detections.** The car's place still has a median of 2 detections within 2.5 m, with largest piece ~3 m long, before and after the exit alike (fragmentation unchanged: ~2 pieces).
  - What changes is that those pieces never carry a YOLO class outside the image.
  - Even in the last second inside the image, only 2% of them do: the car is at the image edge.
- **Why the track stops matching** (replays: 89 lost events; every spawn next to the lost track, with the tracker's own reject reason):
  - speed 179, matched_other 62, dist 57, size 52, veldir 41, height 30, score 21, yolo_base_growth 7, static_anchor 4.
  - The parked-car track has a spurious velocity: median 0.57 m/s, p90 1.4, 56% above 0.5 m/s.
  - 122/143 lost tracks were in state dynamic/potentially_dynamic, so the static anchor does not hold them.
- **Mechanism.** The ego passes at ~10 m/s, so the visible part of the parked car changes (rear → side → the far end). The centroid of the visible pieces slides 1-3 m along the car.
  - The Kalman filter turns that slide into velocity. The prediction then drifts, and the next pieces fail the speed/distance/direction gates.
  - Each of the 2 pieces can match only one track, so the other piece spawns a new track (85% of losses have another track at the spot).
  - Inside the image this is masked: the YOLO mask joins the pieces into one object and the class keeps the identity (class match bonus, classified patience).
- **Box size (the user's question).** The size and YOLO-baseline gates are a minor cause (size 52 + yolo_base_growth 7 of ~450 rejections). The "box change" that matters is the **centroid shift** of a partial view, not a size jump.

## A/B of the two fixes, KITTI GT-free (2/12, laptop, chain_fovexit_ab.sh, sins fovexit-fix 5bd56cb, 1 rep)
Seqs 0001 0009 0011 0015 0019; arms K0 = paper-v2, KEM = A track_edge_motion, KFP = B track_footprint_assoc_margin 0.15, KEF = A+B.
Survival of the tracks of a movable class after leaving the camera FOV (Kaplan-Meier, censored at sequence end / 40 m), all classes:
| arm | n | S(1 s) | S(2 s) | S(5 s) |
|---|---|---|---|---|
| K0 | 466 | 0.80 | 0.66 | 0.36 |
| KEM (A) | 525 | 0.78 | 0.68 | 0.39 |
| KFP (B) | 508 | 0.91 | 0.85 | 0.63 |
| KEF (A+B) | 513 | 0.90 | 0.85 | 0.64 |
Moving persons S(5 s): 0.42 / 0.59 / 0.77 / 0.77; moving cyclists 0.63 / 0.57 / 0.73 / 0.89; vehicles (moving) 0.38 / 0.37 / 0.62 / 0.68.
Still persons (n 19-28): 0.21 / 0.21 / 0.18 / 0.05 (small n). Still/moving split is by the track's own path, so a longer-lived track is more
often "moving": only the "all" row is a fair comparison. Latency unchanged (median 75-125 ms, as K0), 0 drops.
Caveat: survival does not tell a correct track from one held on the wrong object. Decision = CODa dev x3 with GT (running).
