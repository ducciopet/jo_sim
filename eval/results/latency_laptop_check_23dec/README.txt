23/12/2026, LOQ. Analysis only, no new run. eval/scripts/analysis/latency_check.py on the Kingston copies of the 9 latency runs of
30/11 (derived/sins_latency_laptop/coda_new) and of the repeated 3_w2 (derived/sins_rerun_deadstereo_23dec/latency/3_w2_r1).
Same definition as bags/replay/lat_tracks.py and as latency_laptop/summary.json, which is left as it was.
 - 3_w2 with the stereo camera: median 49.8, p90 51.8 ms (50 / 52, as in its manifest), 0 drops; without it: 48.8 / 51.6 (49 / 52).
   The ranges of the paper (medians 48-52 on 8 windows, 26 on the ninth) do not change.
 - 18_w1 (26 ms): the recorded times move in steps of about 25 ms (simulated clock), so a median falls on one step or the next. In 18_w1
   65% of the scans are on the 25 ms step and 34% on the 50 ms one; in 2_w4 47% and 50%, in 2_w3 42% and 55%. Its stereo camera worked.
 - 2_w2: p90 = 100.2 ms, printed as 100 in summary.json; 10.6% of its scans are above 100 ms. "No run has a p90 above 100 ms" is
   therefore true only after rounding.
The detector ms/scan come from the few samples logged in det.log (6-10 per run): indicative only.
