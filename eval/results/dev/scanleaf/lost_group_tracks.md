# 16_w1: person tracks lost out of the camera FOV, first unmatched tick (B0 vs SLG, 3 reps summed)

- B0: episodes 265 | gone 204, unpub:static 28, unpub:dynamic 21, stolen 9, unpub:potentially_dynamic 3
  unmatched ticks per episode (until matched again or end): total 848, median 2, p75 4, p90 7; re-acquired 244 (same track 226)
  detector at the unmatched ticks: no det 310, own det 299, det shared with another person 168, det > 1.2 m 71
  own det vs last track position: n 299, dist median 0.01 p75 0.33 p90 1.08 m; track last seen median 0.10 s ago; track state [('dynamic', 243), ('static', 56)]; det long side median 0.58; det sources [('L', 299)]
    gone: n 204, ticks total 532, median 2
    unpub:static: n 28, ticks total 130, median 4
    unpub:dynamic: n 21, ticks total 153, median 2
    stolen: n 9, ticks total 30, median 3
- SLG: episodes 270 | gone 213, unpub:dynamic 24, unpub:static 24, stolen 9
  unmatched ticks per episode (until matched again or end): total 945, median 2, p75 3, p90 6; re-acquired 249 (same track 231)
  detector at the unmatched ticks: own det 399, no det 308, det shared with another person 162, det > 1.2 m 76
  own det vs last track position: n 399, dist median 0.19 p75 1.13 p90 1.95 m; track last seen median 0.10 s ago; track state [('dynamic', 330), ('static', 63), ('potentially_dynamic', 6)]; det long side median 0.61; det sources [('L', 399)]
    gone: n 213, ticks total 653, median 2
    unpub:static: n 24, ticks total 106, median 1
    unpub:dynamic: n 24, ticks total 156, median 2
    stolen: n 9, ticks total 30, median 3

Last tracker log lines of the lost track ids (gone), most frequent patterns:
  B0: 32x track #N: LiDAR-only fallback matched 'person' via raw ND YOLO projection (no depth coverage) || 12x track #N: first classification 'person' via depth-leaf-direct (mask=L) (hits=N, stationary_ticks=N, confirmed= || 6x track #N: first classification 'person' via lidar-fallback (mask=L) (hits=N, stationary_ticks=N, confirmed=N)  || 2x track #N ('person'): miss not counted against its budget — occluded by a closer, currently-matched track along || 1x track #N: cleared class 'person' — in camera FOV with no fresh YOLO evidence for N ticks, pos=[N,N,N] size=[N,
  SLG: 33x track #N: first classification 'person' via depth-leaf-direct (mask=L) (hits=N, stationary_ticks=N, confirmed= || 15x track #N: LiDAR-only fallback matched 'person' via raw ND YOLO projection (no depth coverage) || 2x track #N: first classification 'person' via lidar-fallback (mask=L) (hits=N, stationary_ticks=N, confirmed=N)  || 2x track #N: cleared class 'person' — in camera FOV with no fresh YOLO evidence for N ticks, pos=[N,N,N] size=[N,
