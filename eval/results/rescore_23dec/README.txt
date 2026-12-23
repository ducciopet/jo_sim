23/12/2026, LOQ. Copy of rescore_22dec with the 40 CODa SINS runs that had no stereo cloud (run_sanity.py check 3b: 3 finals, 37
ablation) replaced by reruns on the LOQ (SINS paper-v2 220a266, eval/scripts/final/chain_dead_stereo_rerun.sh; Kingston
derived/sins_rerun_deadstereo_23dec, 41 runs with the latency one, 18 discarded attempts kept in _failed). An attempt was kept or
discarded on the sanity check only, never on its score. Scripts: rescore_dead_stereo.py, then tables_e3_e4.py,
rescore_e4_ablation.py, rescore_e4_persist_f1.py (RESCORE=rescore_23dec), rescore_e4_extra.sh, pd_on_moving_e4.py,
persist_dead_stereo.py. "DIFFERENT" in ablation.txt is expected: the stored summary holds the faulty runs.
LOQ against the original PC: the 9 latency runs on the LOQ score 56.65 MOTA on the unseen windows, the healthy originals 56.45;
rerun_bias_loq.py compares the single reruns.
before/ (e3 rule) is not in git: Kingston derived/rescore_23dec.
