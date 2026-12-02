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
