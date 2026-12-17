# Paper briefing for the LOQ paper session (17/12, from LOQ - SINS)

BRIEFING from LOQ - SINS (coordinator), at the user's request (17/12): you are THE paper session on the LOQ. Here is where every SINS terminal stands and what remains before submission (RAS). Read jo_sim_sins eval/COORDINATION.md (bb59c59b), section "Paper queue".

0. WORKFLOW
- ~/Desktop/SINS_paper is the private GitHub repo ducciopet/SINS_paper (main). The second writer, "Alienware - SINS paper", edits the same repo.
- Always `git pull --rebase` first; commit + push after each change.
- The Alienware will push its own 17/12 edits:
  - \ifdefined\SINSfinal \draftfalse\fi in main/supplementary;
  - [t] -> [pos=t] float fix in 03 l.10/103, 04 l.35/85/127, 05 l.48, 07 l.64, S2 l.36, preamble \figslot;
  - fig:platform-data caption;
  - .vscode recipes.
  Pull before you touch those lines.

1. RESULTS ARE FROZEN on paper-v2 (sins 220a266); freeze date Fri 19/12.
- Post-paper lines tried 15-17/12, all NOT adopted:
  - VM/VM2 vehicle memory;
  - SM/SM2/SM3 still-object shape memory (SM3: e3 22/45, +0.5 MOTA, no veto, within noise);
  - RS rack split (pdprev seq0 veto).
- No finals rerun; nothing changes in the numbers.
- Details: eval/FUTURE_WORK.md item 8. These belong at most in Discussion/Future work.

2. DONE TODAY (LOQ, user OK): Q3 runtime gaps.
- 07_validation l.37: todo removed. Dynablox now 9/9 windows, median 50-53 ms.
- M-detector: not real time on CODa at 1x (no output); at 0.5x median 54 ms, 7% > 100 ms; JRDB real time.
- LV-DOT: keeps its 33 ms cycle, but its outputs carry no input stamp, so its end-to-end latency is not measurable.
- Same numbers in supp/S3 l.40 and S5 l.11. Source: eval/results/latency_laptop/baselines/q3_summary_17dec.md.
- Open: state the replay rate of the M-detector ACCURACY runs on CODa.

3. FACTS CONFIRMED BY THE USER (17/12)
- Jo's cameras are RealSense D435. The thesis "D455" label is wrong; 07 l.13 is already correct.
- Onboard computer per the thesis Fig. 7.1b: Zotac Zbox H37R3500W (inside the box). Ask the user before closing the 07 l.13 todo with it.

4. STILL OPEN (paper queue)
- Q1 text:
  - 09_conclusion (2 todos), 08_discussion (3, final numbers);
  - 04_method (3: late leaves ~90% -> results/limitations, cite the earlier system, check prop:leaf/debounce/persist).
  - Total today: 36 \tbd and todos in main.tex 11, 07 6, S1 5, 04 3, 08 3, S2 3, 05 2, 09 2, 01 1.
- Q2 small fixes:
  - DOALS min radius \tbd{0.5} (check doals_eval.py);
  - the number of baselines \tbd{eight} vs tab:baselines;
  - DUFOMap "if completed";
  - SimpleTrack bib pages;
  - fig:platform-data without the lab participant;
  - remove the old teaser.
  - Also: CenterPoint-tracker bounds \tbd{76}-\tbd{115} and S3 \tbd values (numbers exist in tab:runtime-baselines; confirm and untbd).
- Q4 fig:res-failures data: needs the NAS, so it is yours on the LOQ. Ask the user before NAS-heavy rendering.
- Figures requested by the Alienware writer:
  - robot photo = thesis Fig. 7.1a (~/Desktop/Oxford_DPhil_proposal/material/Tesi_Duccio_Petreni_Unipi_Final_Version.pdf p.139, original 3024x4032 JPEG; labels go in the caption). It can go to figures/src/robot_photos/ in the repo;
  - dataset frames with GT (CODa, DOALS, JRDB, ForeLab);
  - CODa failure crops (eval/diagnostics/coda_still_funnel.py).
  - All NAS-heavy: user OK first.
- Q6 ForeLab (Exp 4 multi-person + Exp 5 map): RECORDED 15/12.
  - Robot bags: NAS datasets_SINS/forelab/20261215 (2 zips, steady robot + moving robot, ~10.5 min each, not extracted; VLP-16 + front/back D435 compressed + Xsens; no /tf odometry).
  - Qualisys GT: forelab/20261215/mocap_qualisys (5 helmets Casco_* = people + Jo = robot, ~300 Hz).
  - 4K videos: videos/.
  - No SINS run yet. The user has to decide whether ForeLab enters this submission (pipeline: unzip, decompress, mocap -> odom/GT, SINS + baselines, map eval).

5. RULES
- Plain-language reports in Italian to the user.
- No runs without the user's OK (OKs are given in the LOQ - SINS session or typed in yours).
- No tuning on lab sequences.
- Back up to ~/Desktop/claude_account_backup.

Please reply with a short ack and your plan.
