# Missed persons by cause, S2 finals CODa (e3, merged, 3 reps; person = GT class Pedestrian)

CODa dev (9 windows) + unseen 2/3/18 (9 windows), S2 reps 1-3 (selected run per <item>_r<k>/selected.json), e3 view exactly as
the finals (coda_eval.py build_gt + filter_pred with the config stored in each S2 e3 JSON; merged level, 1 m Hungarian match on
the 10 Hz grid = harness.metrics.evaluate). Every GT row of class Pedestrian (range <= 20 m, npts >= 1: the e3 rules) that is a
FN is classified by the pipeline stage where it is lost, checked from the output backwards (first that applies):
  6 swallowed   a published D/PD box contains the GT centre, or a published D/PD within 1 m was matched to another GT (one box
                for two agents)
  5 displaced   a published D/PD centre within 1-2.5 m (published, but beyond the 1 m gate)
  4 static      a /sins/tracker/tracks track with state 'static' within 1 m / box containing the centre (published as static)
  3 unpublished a dynamic/PD track on /sins/tracker/tracks within 1 m that is not on the obstacle topic this tick (gates of the
                obstacle publisher). Tracks the tracker does not publish at all (unconfirmed) are not visible: they fall in 2
  2 no track    a fused detection (/sins/dbscan_detector/fused/detections3d) within 1 m or containing the centre, no track
  1 no detection nothing within 1 m
Messages: the latest at or before the grid time within 0.3 s (as sample_pred's max_pred_age). In/out of the camera FOV from the
GT row's in_fov (nearest annotation of that id).

## dev (27 runs = windows x 3 reps; counts summed over reps)

| FOV | person rows | FN (share) | no detection | detected, no track | track not published | published as static | displaced (1-2.5 m) | swallowed / merged |
|---|---|---|---|---|---|---|---|---|
| in | 9045 | 1627 (18.0%) | 109 (7%) | 290 (18%) | 37 (2%) | 761 (47%) | 387 (24%) | 43 (3%) |
| out | 17493 | 2997 (17.1%) | 554 (18%) | 142 (5%) | 336 (11%) | 716 (24%) | 569 (19%) | 680 (23%) |
| all | 26538 | 4624 (17.4%) | 663 (14%) | 432 (9%) | 373 (8%) | 1477 (32%) | 956 (21%) | 723 (16%) |

## unseen (27 runs = windows x 3 reps; counts summed over reps)

| FOV | person rows | FN (share) | no detection | detected, no track | track not published | published as static | displaced (1-2.5 m) | swallowed / merged |
|---|---|---|---|---|---|---|---|---|
| in | 12621 | 2543 (20.1%) | 150 (6%) | 133 (5%) | 41 (2%) | 256 (10%) | 136 (5%) | 1827 (72%) |
| out | 27993 | 7619 (27.2%) | 758 (10%) | 393 (5%) | 353 (5%) | 3641 (48%) | 907 (12%) | 1567 (21%) |
| all | 40614 | 10162 (25.0%) | 908 (9%) | 526 (5%) | 394 (4%) | 3897 (38%) | 1043 (10%) | 3394 (33%) |

## all (54 runs = windows x 3 reps; counts summed over reps)

| FOV | person rows | FN (share) | no detection | detected, no track | track not published | published as static | displaced (1-2.5 m) | swallowed / merged |
|---|---|---|---|---|---|---|---|---|
| in | 21666 | 4170 (19.2%) | 259 (6%) | 423 (10%) | 78 (2%) | 1017 (24%) | 523 (13%) | 1870 (45%) |
| out | 45486 | 10616 (23.3%) | 1312 (12%) | 535 (5%) | 689 (6%) | 4357 (41%) | 1476 (14%) | 2247 (21%) |
| all | 67152 | 14786 (22.0%) | 1571 (11%) | 958 (6%) | 767 (5%) | 5374 (36%) | 1999 (14%) | 4117 (28%) |

