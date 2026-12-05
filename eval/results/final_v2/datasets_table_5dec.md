# A12 datasets table on the final splits (Dell, 5/12; script eval/scripts/analysis/datasets_table_dell.py on the Dell, JSON in Dell eval/results/final_v2/dell_5dec/, NAS copy with the D7 batch)

Definitions: scans = sensor scans (CODa last-first+1 from the GT json; KITTI/JRDB annotated frames; DOALS all scans);
annot.fr = distinct stamps in the scored GT CSV; dur = sum over sequences of the ANNOTATED span; agents = distinct GT track
ids summed over sequences (a person seen in two windows counts twice); agent-frames = GT rows with track_id >= 0 at all
ranges; groups = det_quality.grp; scored = rows kept by the e3 rules (20 m CODa, 40 m KITTI image_02 FOV, 15 m JRDB; hidden /
undefined ignored), from the S2 e3 JSONs.

| dataset | seqs | scans | annot.fr | dur [s] | person agents / agent-frames | bike | vehicle | other | scored frames person/bike/vehicle/other |
|---|---|---|---|---|---|---|---|---|---|
| CODa dev (0/10/16) | 9 | 4180 | 2380 | 237.1 | 99 / 13927 | 37 / 9205 | 15 / 1821 | 1 / 208 | 8924 / 2980 / 699 / 45 |
| CODa 11/12 | 6 | 2770 | 1470 | 156.4 | 83 / 11644 | 6 / 875 | 72 / 7336 | 0 | 6669 / 93 / 3445 / 0 |
| CODa unseen 2/3/18 | 9 | 3685 | 1950 | 208.3 | 159 / 18764 | 52 / 7619 | 30 / 1965 | 0 | 13714 / 1494 / 896 / 0 |
| KITTI tracking (21, FOV-cut GT) | 21 | 8004 | 7758 | 794.1 | 167 / 11470 | 37 / 1938 | 649 / 31774 | 12 / 595 | 9747 / 1476 / 17873 / 376 |
| JRDB | 6 | 7428 | 7428 | 494.8 | 637 / 370906 | 0 | 0 | 0 | 258857 / 0 / 0 / 0 |
| DOALS | 8 | 12825 | 80 annotated scans | - | no agent GT: per-point dynamic masks on 10 scans per sequence | | | | |
| Lab (mocap) | 6 | - | 2871 | 349.1 | 6 / 2871 (1 person per seq) | 0 | 0 | 0 | - |
