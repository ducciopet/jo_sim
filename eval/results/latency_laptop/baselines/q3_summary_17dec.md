# Q3 (tab:runtime gaps) from existing LOQ runs, 17/12 (no new runs needed)
Source: eval/results/latency_laptop/baselines/ros1_latency.jsonl (runs of 1-2/12 on the LOQ, foreign-load gate "quiet") + bags/*_out/LAT_*.

Dynablox, CODa 2/3/18, 9 of 9 windows, 1x end to end: median 50.3-53.1 ms, p90 59.5-65.0 ms, max <= 84.2 ms, 0 scans over 100 ms, dropped 1.2-2.3%.
  (paper still says "5 of 9 windows": the remaining 4 were already measured on 1/12.)
M-detector, CODa 2/3/18 at 1x: no output on the 5 windows tried (output bags 4 KB): with the 128-beam OS1 it drops scans at 1x and
  then pairs clouds with the wrong odometry (run_mdetector_coda.sh header) -> not real time on CODa on this laptop.
  At 0.5x (coda2_w1, diagnostic): median 54.2, p90 72.8, max 377.8 ms, 7% over 100 ms. JRDB (VLP-16, 1x, 6 seqs): median 17.1-24.6, p90 27.4-34.3 ms.
LV-DOT, lab 6 seqs (RGB-D + LiDAR): its markers carry no stamp of the input (header stamp 0), so the end-to-end latency per scan
  cannot be read from its output. It runs its stages on fixed 33 ms timers: published cycle median 30.4-30.9 ms, p90 40.5-49.7 ms,
  max 61-246 ms, <= 0.1% of cycles over 100 ms -> it keeps its 30 Hz cycle on this laptop.
Open: the rate used by the M-detector ACCURACY runs on CODa (1x vs 0.5x) should be stated in S1/S3.
