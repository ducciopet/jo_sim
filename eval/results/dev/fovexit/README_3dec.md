# FOV-exit fix: what to run on 3/12 morning (prepared 2/12)

1. Verdict: `python3 eval/scripts/analysis/fovexit_cmp.py` (after chain_fovexit_ab.sh prints FOVEXIT CODA DONE; persistence recomputed
   from the bags with per-class groups person / cyclist / vehicle, gap 0.5 s; nice -n 19 if the lab arms are still running).
   Rule (as NW/RQ): an arm is adoptable if e3 all AND e3 testing reach >= 19/27 wins vs B0 with no seq veto (seq 0, 10, 16).
   KITTI GT-free survival (eval/diagnostics/kitti_fov_exit/README.md) is supporting evidence only; KITTI accuracy never drives the choice.
2. If an arm passes and the user adopts it (-> paper-v3):
   - `bash eval/scripts/final/make_v3.sh <FP|EF|EM>` (profiles <base>_v3; KITTI on top of v2pbjgft = the real-time budget rule);
   - tag sins fovexit-fix as paper-v3 (5bd56cb, or later if changed), tag jo_sim;
   - lab PC (user OK typed in the lab session): pull, build, then `bash eval/scripts/final/final_chain_v3.sh` (same order/gate/reps as v2, ~17 h);
   - decide with the user which ablation arms to rerun on v3 (only the tracker-related ones are affected).
3. Facts to keep in mind when deciding:
   - fix B acts only outside every camera FOV: on DOALS (no camera) it acts everywhere, on JRDB (360 deg cameras) never. Neither is in the
     dev A/B; DOALS has no dev split. State it, or check the CODa LiDAR-only ablation arm if needed.
   - the CODa 2/3/18 test windows were already scored with v2: rerunning them with v3 is fine only because the choice uses dev data only; declare it.
   - latency of the A/B runs is indicative: two light figure renders (2/12 ~16:05 and ~16:25) overlapped a few CODa runs.

## Verdict 3/12 00:40 (fovexit_cmp_coda.txt)
- EM (edge motion): e3 13/27, pooled MOTA 57.6 -> 57.3, no veto -> **fails 19/27**.
- FP (footprint assoc): 11/27, MOTA -4.1, **VETO seq 0 (61.7 -> 52.0) and seq 10 (48.4 -> 41.0)**.
- EF (both): 4/27, MOTA -6.5, VETO seq 0 and 10.
- Latency identical (median 50 ms, p90 median 73-75, 3/27 p90 > 100 in every arm incl. B0: runs overlapped figure renders).
- Persistence after exit (gap 0.5): no consistent gain; FP/EF lower identity at exit (0.942 -> 0.894/0.931).
- **Decision by the pre-declared rule (user 2/12): stay on paper-v2; KITTI parked-car loss after FOV exit is stated as a limit. No paper-v3 from the tracker side.**

## Detection baseline (det_quality, 108 runs = 12 replicas of the same detector)
eval/results/dev/detq/fovexit/noise_floor.{txt,json}: mean, sd, min-max over replicas. Vehicles fragmented 66.9% (sd 1.0), one_good 16.9% (sd 1.0); persons covered 96.4, swallowed 1.2; bikes noisy (fragmented 9.8-21.0).
