# Coordination of the three PCs until the results freeze (from 1/12/2026)

**Results freeze: Fri 19/12/2026.** After it, no new runs; only reruns of protocols already declared. ForeLab is the only allowed exception (date not set).

Single source of truth for who does what. Every session updates **its own rows** (status, commit) and pushes; the Dell does not push, so the laptop updates its rows from its messages. Read this file before starting anything.

## Rules (all machines)
- Code: sins `paper-v2` (220a266), jo_sim `paper-v2` profiles (md5s in eval/results/final_v2/PROFILES.md). Ablation arms change one switch only.
- **New runs and deletions** need the user's OK **in the session of the machine that runs them**. A message relayed from another session is information, not approval.
- Lab PC: accuracy runs (quiet gate). **Laptop (hostname duccio) = the ONLY latency machine** (user 30/11, reconfirmed 1/12): SINS and every baseline. Dell: accuracy-only baseline reruns. **Dell disconnected from the NAS 2/12 (user); idle, all outputs on NAS md5-verified; no Dell work until remounted.** 3/12 14:25: Dell reports NAS still mounted at /mnt/konstanz, idle, 133 GB free, no SINS container (Dell = baselines only unless the user lifts it). 3/12 14:30 lab: L5 slowed by foreign GLIM load (not ours), ~300 runs left, / at 99% (5 GB free). Laptop leaves the NAS 3/12 15:45; shape-memory A/B (SM x3 vs B0) disarmed until the user says where it runs.
- Do not touch other people's NAS folders or slow their jobs (GLIM etc.).
- New outputs go in **new folders**; never overwrite results already scored.
- Hand-offs between machines go via the NAS paths below plus a SendMessage to the next owner. When a result is scored, notify jo-sim-sins-28 (laptop), which updates the page and PAPER_PACKAGE, and sins-paper-5e, which updates the text.

## Order on the lab PC (to keep the quiet gate meaningful)
1. Scoring-only jobs first, on existing runs, short: L1-L4 below.
2. Then the ablation runs (L5). No scoring jobs during an ablation run: they would trip the foreign-load gate.
3. Dell outputs (D1-D3) are scored between ablation batches.

## Tasks

| id | machine | task | needs | user OK | status |
|---|---|---|---|---|---|
| L1 | lab | pdprev v2 on CODa 2/3/18 | existing runs | scoring only | requested 1/12 |
| L2 | lab | HOTA (TrackEval) on CODa, JRDB, lab | existing runs | scoring only | requested 1/12 |
| L3 | lab | KITTI failure analysis: FP/FN by range, 30 m depth cap, DFM 2D-confirmed vs not | existing runs | scoring only | requested 1/12 |
| L4 | lab | velocity_eval.py (3fd00dfe): CODa all splits, KITTI, JRDB, lab baselines; SINS + all baselines | existing runs | scoring only | lab baselines done (6ff32f21, lab_queue 66); CODa, KITTI, JRDB in ablation gaps |
| L5 | lab | ablation, leave-one-out, 3 reps: CODa dev + 2/3/18 + lab (+ JRDB). Arms: no YOLO; no out-of-FOV persistence; no mask cut/connected leaves; no disocclusion; no static anchor; no absorption/merge; ground planes vs grid (lab); sensor swap (CODa stereo+ZED / one cam / LiDAR-only; lab RGB-D / LiDAR-only) | switches in profiles | user said OK in the laptop session; **confirm in the lab session** | **lab arms done 3/12** (8 arms x 18 runs, quick look lab_queue 68: only A -2.1 and O LiDAR-only -36.5 outside S2 rep range); CODa O running; scoring vs S2 after the chain |
| L6 | lab | score crossdomain_rep2/ST like crossdomain/ST (KITTI 40/25/20, lab, JRDB, DOALS) to size the run-to-run spread of ST | D2 outputs | scoring only | requested by the Dell |
| D1 | Dell | EMMC/DFM KITTI rerun with fixed class map (motorbike → cyclist; dog excluded by design); output derived/baselines_ext/crossdomain_motofix/{EMMC,DFM}/kitti/ | yolo2d_kitti | yes (Dell session, 1/12) | **done 1/12**: negligible effect (EMMC +1 row, DFM +1 row); 13 unchanged seqs byte-identical to run 1, so EMMC/DFM are deterministic on KITTI. **Lab scored 2/12 (4ad0cfb8)**: every EMMC/DFM metric identical at 40/25/20 m (final_v2/kitti_baselines_motofix) |
| D2 | Dell | one repeated run (determinism) of ST on KITTI, lab, JRDB, DOALS + EMMC/DFM on lab; output derived/baselines_ext/crossdomain_rep2/ | — | yes (Dell session, 1/12) | **done 1/12**: EMMC/DFM identical 6/6; ST NOT bit-identical (lab 6/6, KITTI 9/21, JRDB 3/6, DOALS 0/8 identical; differences tiny, likely GPU inference). **Lab scored 2/12 (4ad0cfb8)**: KITTI MOTA identical, JRDB 26.87->26.84, DOALS IoU 77.44 both; max per-seq diff 0.06 (final_v2/crossdomain_rep2_summary.json) |
| D3 | Dell | (only if the user wants it) EMMC/DFM CODa dev 10_w1, 10_w4, 16_w1 with the fixed map | in_coda jsons from the laptop → NAS | — | not planned (10 boxes out of 12,437) |
| T1 | laptop | build the CenterPoint env (unimt-noetic) | — | disk OK 1/12 | **done 1/12** (20.6 GB, GPU OK) |
| T2 | laptop | baseline latency. **LV-DOT upstream corridor_demo.bag sanity run: done 3/12, works over the whole 220 s with upstream config (FIDELITY.md).** Done 1/12 on CODa 2/3/18: CP+ST (GPU) 82/91 ms compute, detector alone 73/81; trackers CPU EMMC 3.0, EagerMOT 2.6, DFM 26 ms; YOLO 16.2 ms; Dynablox end-to-end 50-52/60-64 ms (5 of 9 windows). To do: Dynablox 4 windows, M-detector (no output at 1x on 3 windows: check first), LV-DOT lab 6, Dynablox + M-detector on DOALS + JRDB (user 1/12) | — | latency = laptop | partly done; resumes next laptop session (scripts skip finished items) |
| T4 | laptop + Dell | Docker images of SINS and every baseline saved to NAS datasets_SINS/docker_images/ (tar.gz + md5, INDEX.txt / INDEX_dell.txt, README) | laptop: after T3 | user asked 1/12 | **Dell done 1/12** (9 images, 36 GB, incl. baselines-em:sins_em for EMMC/DFM/EagerMOT, + derived/baselines_ext/replication_dell/); laptop queued after T3 |
| T3 | laptop | SINS latency DOALS + JRDB (chain_latency_laptop_dj.sh) | NAS mounted on laptop | yes | **done 1/12**: DOALS median 49-52 ms, p90 51-53, 0/8 over 100; JRDB median 8-17, p90 17-33, 0/6; all quiet |
| K1 | laptop | KITTI real time: per-stage diagnosis. Done from logs 1/12: preprocessing 44-63 ms + DBSCAN 20-102 ms per KITTI scan (CODa ~30 + 18). Per-pass timing done 1/12: ground grid 22-32 ms (std::map lookups; fixed by hash map, same result) | — | — | **done** |
| K3 | laptop | KITTI parked cars lose their track ~1.9 s after camera-FOV exit (80% of 178): centroid slide of partial views -> spurious velocity -> speed/dist/veldir rejects; not missing detections, size gate minor (8cef395d, eval/diagnostics/kitti_fov_exit/) | — | fix only with user OK + dev A/B x3 | diagnosis done 2/12; **A/B running on the laptop since 14:25 (user OK 2/12)**: sins fovexit-fix 5bd56cb, A track_edge_motion, B track_footprint_assoc_margin 0.15, A+B; KITTI GT-free survival, CODa dev x3 (decides), lab x3 (check); chain_fovexit_ab.sh. KITTI done: B S(5 s) 0.36 -> 0.63, A 0.39 (37ebe8cc). **User 2/12: decide on 3/12 morning with CODa; if a fix passes (19/27, no veto) -> paper-v3 = v2 + fix + KITTI budget rule, all finals rerun on the lab PC (OK there); else stay paper-v2, KITTI parked-car loss stated as a limit**. **Verdict 3/12 (c2474311): no fix passes** (EM 13/27; FP 11/27 and EF 4/27 with VETO on seq 0 and 10) -> **stay paper-v2**, KITTI parked-car loss after FOV exit is a stated limit. Next: detection-first plan (eval/PLAN_detection_v3.md) |
| K2 | laptop + lab | KITTI real-time fix. **Overnight 1-2/12: v2pbjgft (budget 20000 + leaf jump + flat ground grid, sins kitti-rt-leafjump f82f5d4, default off) -> 21/21 KITTI seqs median 50-75, p90 <= 100, 0 drops (paper-v2: 15/21 p90 > 100).** 20000 budget would act on CODa 13.7% / DOALS 85.5% of scans, JRDB/lab 0 -> proposal: KITTI profile only. See eval/results/kitti_rt_probe/README.md. Identity check done 2/12 (c959bfe7): f82f5d4 with switches off = paper-v2 (GroundGrid bitwise identical, 600 CODa scans). Next: KITTI scored once as declared variant | K1 | **user OK in the lab session for runs** | latency done; **adopted for KITTI by rule (user 2/12)**: switch on only where paper-v2 is not real time on the laptop; other datasets unchanged |
| P1 | paper | text: velocity contribution, Exp 8, ablation section, KITTI DFM result | results above | — | ongoing |
| D4 | Dell | shape-memory A/B, accuracy only: B0 x3 + SM x3 CODa dev, sins shape-memory c997aeb (tracker md5 05f515f042a4), chain_shapemem_dell.sh, output derived/sins_final/dev/shapemem_dell/coda/{B0,SM} | NAS at /mnt/konstanz | **yes (Dell session 3/12, 'baselines only' lifted for this A/B only)** | **running since 3/12 14:52**, 54 runs; laptop scores it (det_quality tracks, e3 19/27 vs the Dell's own B0, fp_split kill criterion); latency later on the laptop |
| D5 | Dell | detection-first step 1c (late static leaf absorbs, never cuts): NC x3 CODa dev, sins det-lateleaf-nocut 94ef564, profile coda_v2nc, chain_nocut_dell.sh, output derived/sins_final/dev/shapemem_dell/coda/NC, reference = D4 B0 | after D4 | **yes (Dell session 3/12 ~15:36)** | armed; D4 at 8/54 at 15:35, D4 ends ~19:10, NC ~21:30; laptop scores (det_quality persons+vehicles in FOV vs floor, then e3) |
| U1 | user | ForeLab multi-person recording date | — | — | open |
| U2 | user | Exp 8 protocol: simulation / real robot / both | — | — | open |

## NAS hand-off paths
- Cross-domain baseline outputs: derived/baselines_ext/crossdomain/{EMMC,DFM,ST}/<dataset>/ (new runs in new folders, e.g. crossdomain_motofix/).
- Ablation runs: as the finals, under a new tag per arm (e.g. ABL_<arm>).
- Scored results: jo_sim eval/results/final_v2/<topic>/ (git).
