# A16 limitations numbers on the final S2 runs (Dell D7 item 4, 5/12; Dell eval/results/final_v2/dell_5dec/limitations/, script eval/scripts/analysis/limitations_dell.py on the Dell)
SINS v2 S2, CODa dev 9 + 11/12 6 + unseen 9 windows, every rep (90 runs); GT rows range <= 20 m, npts >= 1 (det_quality rows); pooled over reps.

| limitation (paper wording) | definition | dev | 11/12 | unseen | all |
|---|---|---|---|---|---|
| sparse persons, no cluster (cited 3.6%) | person rows with no fused detection (det_quality not covered) | 3.56 | 3.00 | 3.21 | 3.30 (in FOV 2.43, out 3.55) |
| same, moving persons only (GT speed >= 0.3 m/s) | | 3.13 | 2.34 | 2.56 | 2.77 |
| bikes not covered | | 11.0 | 24.9 (1617 rows) | 17.1 | 13.5 |
| swallowing, persons (cited 1.2% / 2-3%) | det_quality swallowed | 1.20 | 2.51 | 1.06 | 1.44 |
| swallowing, bikes | | 5.44 | 1.48 | 21.97 | 10.87 (out FOV 13.5, in 1.6) |
| range boundary (cited 1.7%) | FN rows with GT range >= 19 m / all scored e3 rows (own Hungarian matching, approx.) | 1.64 | 2.64 | 0.95 | 1.62 |
| exit loss lands on a static re-born track | exit_loss_causes.py gap 0.5, of out-of-FOV exit events | 26.8 (59/220) | 10.6 (15/141) | 6.7 (10/149) | 16.5 (84/510) |
| same, track unclassified at the exit | | 3.2 | 3.5 | 0 | 2.4 |

The handoff's "unclassified out-of-FOV persons held static (~5%)" (PAPER_HANDOFF_25nov.md:133, v1 era) has no recorded definition and is not reproduced; use the last two rows.
M-detector crashes: KITTI fidelity campaign (Figshare, 20 seqs, no 0001) 2/60 sequence-runs = 3.3%, each repeated once; 21-seq tracking runs 2/63 logs with a dynfilter death (0001 r1, 0004 r3; rerun status unknown). CODa 1/31, DOALS 5/29. Dynablox 0/240.
