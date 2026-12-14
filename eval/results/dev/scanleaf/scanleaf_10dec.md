# Scan leaf (V7), laptop smoke 10/12/2026, CODa 10_w1, one run per arm (sins v4-scanleaf 66b9680)

1. **What changed (all switches default off).**
   - preprocessing `yolo_scan_leaf`: the leaves come from the scan's own LiDAR points projected into the mask of the image nearest the scan, published with the scan stamp. Includes camera pose at image time, skew + plumb_bob, ByteTrack-velocity compensation, and an `edge` flag.
   - detector `fusion_leaf_wait_sec`: waits only for the own-scan leaves. `fusion_edge_leaves_class_only`: a border leaf gives its class but never cuts.
   - YOLO `outputs_only`: detections and mask are published first, with no annotated image.
   - per-camera `image_time_offset`.
   - detector `yolo_refine_footprint_cut`.
2. **Before (paper-v2).** The leaf fused with a scan is about 100 ms old ("scan - leaf stamp median 100 ms"), so 657 of about 1000 leaves gave only their class.
3. **Timing.**
   - With the scan leaf, every fused leaf has the scan's own stamp (median 0 ms).
   - Without `outputs_only`, YOLO published 40-50 ms after the image, and stereo own-scan leaves were found for only 40-64% of scans. With it: 93-97%.
   - Front ZED (9 Hz, irregular): 66-89% of scans have an image within 60 ms.
   - The detector waits a median of 20 ms (p90 35).
   - Tracks are published +25 ms later than B0. That figure comes from bag record times quantised to 25 ms; it must be re-measured with the latency protocol.
4. **CODa stereo timing error.**
   - LiDAR-on-image overlays: the stereo frame stamped like scan i shows the scene of scan i+1. Static truck/cart points are about 15 px off at offset 0 and aligned on the previous frame (stereo_person_img*.png).
   - The front ZED is aligned (front_person_img-12ms.png).
   - Cause: `coda_stereo_bag.py` stamps frame i with scan i.
   - Handled by `stereo_camera.image_time_offset: 0.1`. Paper-v2 used late (-100 ms) stereo leaves, which by chance pointed at the right image.
5. **Smoke results (single runs; 10_w1 MOTA swings ±10 between runs on FP alone; n = 51 in-FOV person rows): direction only, no decision.**

| arm | MOTA | FP | FN | IDSW | F1 D | F1 PD | person in-FOV fragmented | vehicle in-FOV fragmented / one good |
|---|---|---|---|---|---|---|---|---|
| B0 coda_v2sf | -7.9 | 432 | 165 | 18 | 87.8 | 71.6 | 5.9 | 76.0 / 23.6 |
| SL scan leaf | -6.3 | 403 | 187 | 16 | 90.1 | 59.6 | 23.5 | 74.9 / 23.3 |
| SLO + stereo offset | -11.4 | 459 | 156 | 20 | 90.9 | 71.7 | 27.4 | 68.4 / 30.6 |
| SLF + footprint cut | -18.9 | 482 | 182 | 14 | 89.9 | 62.1 | 17.6 | 72.4 / 25.1 |

6. **Person splits.** An on-time leaf now cuts the cluster. The upper body is classed and the legs/lower part (outside the mask) become a second box, while B0's late leaves only labelled. The footprint cut reduces this, but it is not gone.
7. **Next.** A/B x3 on 9 CODa dev windows (Dell, needs the user's OK there), arms B0 / SLO / SLF, detection gate + e3 rule. The laptop disk is full (3.7 GB free), so dev windows cannot be staged here.

## Automatic image-time offset (user 10/12: must be automatic on a robot), sins cb8a9d7
8. **Why the stamps cannot be used.** The stamp itself is wrong in a dataset or driver error, so only the data can reveal the offset. The estimator: for an older scan, every candidate c in -1..+1 s (0.05 steps) projects the scan, with the camera pose at image stamp + c, into the image whose stamp + c is nearest the scan. Per YOLO mask, it measures the distance between the mask's pixel centroid and the image centroid of the LiDAR part that falls most in the mask, in mask widths. Candidates are compared on the same scan, the scores decay over time, and the offset switches only on a clear minimum (>= 4% of a mask width below the curve mean) that beats the current offset by more than twice its standard error.
9. **Rejected scores.** Mask/LiDAR F1 and depth-to-LiDAR distance both drift with forward motion: an object-size or depth-scale error looks like a time shift. The centroid score is scale-free.
10. **Validation.**
    - KITTI 0001 (hardware-synchronised): sharp minimum at 0.00 s (-16% vs neighbours -13%); the offset is kept at 0.
    - CODa 10_w1 with a known +0.2 s error on the stereo stamps (YOLO `test_stamp_shift`): the curve minimum moves from 0.35-0.40 to 0.15-0.20, i.e. by -0.2; front unchanged.
11. **CODa values.**
    - Stereo: about +0.35 s, not +0.1 as judged from the overlays (those were too coarse to tell).
    - Front ZED: flat curve, estimate stays near 0 (-0.1).
    - So V7 on the Dell (fixed stereo 0.1) uses a wrong stereo offset. Profiles coda_v4slw / coda_v4slwf: estimator on, stereo start 0.35.

## V7b verdict (Dell, 10/12 21:50; logs on NAS derived/sins_final/dev/scanleaf2_dell/scanleaf_verdict_{SLW,SLWF}.log)

82 runs, all SANITY OK; paper-v2 restored on the Dell (nodes identical).

| arm | e3 wins | pooled MOTA (B0 59.3) | per sequence (seq 0 / 10 / 16) | FP | IDSW | PD F1 |
|---|---|---|---|---|---|---|
| SLW | 10/27 | 57.0 (-2.3) | 61.3 / 53.0 / 58.8, **VETO 16** | 1209 -> 1396 | 162 -> 258 | 53.2 -> 50.9 |
| SLWF | 9/27 | 58.0 (-1.3) | 63.2 / 51.7 / 61.3, **VETO 16** | 1209 -> 1406 | 162 -> 193 | 53.2 -> 51.4 |

**Both arms are rejected.**
- **Seq 16** (stereo camera only) carries the loss: +300..+380 errors per run in SLW.
- **The likely confound is the stereo offset.** V7b starts stereo at 0.35 s, but the GT-vs-YOLO measurement (eval/analysis/coda_cam_offset) gives about 0 s on seq 16 and seq 2/3/11/12/18, and +0.3..0.5 s only on seq 10. The online estimator moved it in only a few runs.
- **Seq 10**, where 0.35 s is right, improves in both arms: 51.3 -> 53.0 (SLW) and 51.7 (SLWF).
- **Next fair test (V7c):** the per-sequence measured offsets fixed (stereo 0.4 on seq 10, 0 elsewhere; front 0), with the online estimator off.

## V7c verdict (Dell, 11/12 04:30) — rejected as run

Per-sequence measured offsets (stereo +0.4 on seq 10, 0 elsewhere; front 0; estimator off). Chain 81/81 sanity OK, own-scan leaves missed max 2/300, paper-v2 restored on the Dell (220a266). Authoritative logs: NAS derived/sins_final/dev/scanleaf3_dell/scanleaf_verdict_{SLX,SLXF}.log.

| Arm | e3 wins | pooled MOTA (B0 58.9) | IDSW (B0 134.7) | FP (B0 1330) | veto |
|---|---|---|---|---|---|
| SLX  | 11/27 | 57.7 (-1.2) | 243.0 | 1364 | seq 16 (64.4 -> 60.6) |
| SLXF | 10/27 | 59.2 (+0.3) | 196.0 | 1257 | seq 16 (64.4 -> 63.0) |

- Seq 0 improves strongly in both arms (60.1 -> 64.3 / 63.6); seq 10 slightly (+0.5 / +1.4); seq 16 loses in every rep.
- ID switches rise +45..80% in both arms: the main cost. Published-as-static persons also rise (1368 -> 1526 / 1487).
- So the wrong offset was not the whole story (V7b confound removed, verdict unchanged). Next: diagnose IDSW and seq 16 on existing outputs before any new run.

## V7c diagnosis (11/12, laptop, existing outputs only): the extra ID switches are stacked residues of the leaf cut

Scripts `eval/scripts/analysis/idsw_diag.py` (IDSW events, count checked = coda_eval 51/51 on B0 16_w1 r1) and `idsw_stacked.py`;
outputs `idsw_diag.log`, `idsw_diag_events.csv`, `idsw_diag_runs.csv`, `idsw_diag_stacked.csv` here.

- Extra IDSW are in the camera FOV (B0 96 -> SLX 201 / SLXF 153 per rep; outside FOV unchanged ~40), mostly persons (53 -> 127 / 82), and of kind
  "swap" (11 -> 70 / 37): the GT object is held by two live tracks 0.1-0.3 m apart that alternate (ping-pong 49 -> 151 / 92).
- Concentrated in 16_w1 (45 -> 136 / 83) and 10_w4 (19 -> 46 / 44); w1 improves (41 -> 24 / 28). Track counts and short-lived tracks unchanged.
- Cause at the detector: two fused detections stacked on one object (centres < 0.4 m), B0 57 -> SLX 457 -> SLXF 263 per rep (16_w1: 19 -> 345 -> 200);
  88% are a person-classed leaf object + an unclassed piece. Example 16_w1 r1 GT 4, t 7-8 s: B0 one object 1.05 x 0.71 x 1.5 m; SLX the leaf
  cut gives the person 0.65 x 0.42 x 1.15 m (z 2.28) and leaves a 1.06 x 0.73 x 0.4 m piece at z 3.03, published dynamic as a second track.
  SLXF (footprint cut) halves it but the piece is wider than the leaf footprint, so part stays.
- Proposed fix (physical, switchable, default off): after a leaf cut, a leftover piece of the same cluster whose horizontal centre lies inside
  the leaf object's footprint (+ margin) and that no other leaf claims rejoins the leaf object: two objects do not stand stacked on one footprint.

## Rejoin stacked pieces (sins 650458c, `yolo_refine_rejoin_stacked`), Dell smoke 11/12, 16_w1 rep 1, one run per arm (not a verdict)

| run | MOTA | IDSW | FP | FN | stacked pairs | swaps |
|---|---|---|---|---|---|---|
| SLX (same build) | 61.3 | 145 | 254 | 2034 | 344 | 55 |
| SLXR | 64.4 | 50 | 99 | 2091 | 18 | 4 |
| ref. V7c B0, mean of 3 | 64.4 | 45 | | | 19 | |

450 pieces rejoined. Stacked pairs back to the B0 level; FN +57 (to check in the A/B). Next: Dell A/B x3 B0 vs SLXR (coda_v4slxr, seq 10: coda_v4slx10r, sins 1da7d01), needs the user OK in the Dell session.

## V7d verdict (11/12, Dell, B0 vs SLXR x3, sins 1da7d01): REJECTED under rule 19/27

Dell run 11:17-15:32, 54 runs all sanity OK, max drops 1.17% both arms; scoring scanleaf_cmp.py ARMSEL "B0 SLXR" TAGDIR=scanleaf4_dell (NAS derived/sins_final/dev/scanleaf4_dell/V7D_DELL_SUMMARY.txt, scanleaf_verdict_SLXR.{log,json}).

| view | wins | MOTA B0 -> SLXR | note |
|---|---|---|---|
| e3 | 14/27 (p 0.50) | 59.0 -> 59.3 (+0.3) | seq0 61.1->63.3, seq10 51.3->51.9, seq16 64.1->63.7 |
| e3 test | 13/27 | 57.3 -> 56.9 (-0.3) | **veto seq 16** (61.6 -> 60.3) |
| e3ib | 14/27 | 60.2 -> 60.6 | e3ib test veto seq 16 |
| pdprev | 15/27 | 47.7 -> 49.5 (+1.8) | test 44.5 -> 45.8 |
| state | 14/27 | 60.1 -> 60.5 | F1 PD 52.9 -> 51.5, D 90.3 -> 90.4; pdprev F1 PD 40.0 -> 43.2 |

Pooled (e3, mean of 3): FP 1278 -> 1265, FN 3700 -> 3693, IDSW 161 -> 142. Missed persons: displaced 997 -> 1079, swallowed 730 -> 704, published static 1437 -> 1452, no detection 668 -> 676.

Reading: the rejoin fix removed the V7c identity damage (IDSW now below B0: 142 vs 161; V7c SLX 243), so the stacked-residue diagnosis was right. But the scan leaf itself is not a clear gain: +0.3 MOTA, 14/27, seq 16 test vetoed; persons displaced by the cut rise (+82). Not adopted; switches stay default off. Best partial signal: seq 0 (+2.2) and pdprev (+1.8).

## Cut audit (11/12, user question: how many cut objects were really merged?) — eval/scripts/analysis/cut_audit.py -> cut_audit.{csv,md}

V7d SLXR logs (det.log 'ACCEPTED ... fused obj BEFORE cut'), wall time aligned to bag time with the published fused detections (offset 0.6-0.9 s, 67-100% of sampled cuts land on a fused detection within 0.3 m); GT agents at the nearest annotated frame. w2, w3 have no cuts in the logs. ~4840 cuts per rep.
- person (3450/rep): pre-cut box already fits the GT person (within +0.5 m) 86%; merged with another agent 0%, with clutter 1%; no GT agent within 0.7 m 12%.
- bicycle (614/rep): fits 85%, two+ agents 11% (racks), no GT 5%.
- vehicle (777/rep): fits 39%, no GT agent within 0.7 m 60% (partial views: leaf centre far from the GT centre, or unannotated parked vehicles — not separated here).
- leaf box narrower than the pre-cut box by > 0.2 m: 26-29% for every class.
Reading: almost every cut acts on an object that was already right; truly merged objects are ~1-2% (bikes in racks 11%). Supports a conditional cut (only with physical evidence of a merge), user design 11/12.

## Gated cut (V7e, prepared 11/12, user: "prepara il taglio condizionato") — sins v4-cutgate, switch `yolo_refine_cut_gated` (default off)

An on-time leaf always labels its object and joins its fragments; it CUTS only with evidence of a merge: (a) >= 20% of the points outside the leaf footprint AND a footprint longer than the class can be (person 1.0, bicycle 2.0, motorbike 2.5, car 5.5, truck 12, bus 14 m), (b) object taller than the leaf by > 1 m, (c) another leaf centre of the same camera/scan inside the object. Counters in the 'fused leaves' log line (kept whole / sideways / tall / multi-leaf).
Offline estimate on V7d SLXR rep-1 logs (eval/scripts/analysis/cut_gate_estimate.py; side trigger approximated by footprint area): objects cut 100% -> 4.4% (person 5.3%, bicycle 2.8%, vehicles 1-1.4%); without the class-size term 20-46%. The multi-leaf trigger almost never fires on CODa (racked bikes are already separate objects).
Profiles coda_v4slg (= v4slxr + gate) and coda_v4slg10 (= v4slx10r + gate). Laptop smoke not possible (CODa bags not local, disk 3.6 GB free): Dell smoke 16_w1 rep 1 first (counters, MOTA vs V7d), then A/B x3 B0 vs SLG, rule 19/27 + veto; needs the user OK in the Dell session.

## V7e verdict (Dell, 11/12 16:09 -> ~20:30, B0 coda_v2sf vs SLG x3, sins 608c0bf): NOT adopted under rule 19/27, best scan-leaf result so far

54 runs SANITY OK, 0 reruns, max drops 1.33 / 1.83%; chain stopped once after rep 1 for a bug in the Dell's own check (0/0 counters on w2 read as missing), fixed and resumed, rep 1 kept. Files: NAS derived/sins_final/dev/cutgate_dell/{V7E_DELL_SUMMARY.txt, scanleaf_verdict_SLG.{log,json}}.

| view | wins | pooled MOTA B0 -> SLG | per sequence (0 / 10 / 16) |
|---|---|---|---|
| e3 | 16/27 (p 0.22) | 59.1 -> 60.3 (+1.1) | 56.0->63.1, 52.8->52.1, 64.6->65.5 |
| e3 test | 13/27 | 57.6 -> 58.4 (+0.8) | 53.7->63.5, 53.0->51.9, 62.3->62.0 |
| e3ib | 17/27 | 60.3 -> 62.0 (+1.7) | |
| pdprev | 15/27 | 49.4 -> 50.9 (+1.5) | seq 16 53.1->57.0 |
| state | 16/27 | 60.3 -> 61.4 (+1.2) | |

Pooled e3 (mean of 3): FP 1274 -> 1201, FN 3695 -> 3646, IDSW 151 -> 132; F1 PD state 53.5 -> 53.7, pdprev 44.2 -> 46.1, D 90.4 -> 90.5. No sequence veto (largest per-sequence loss: seq 10 test -1.1). Missed persons: displaced (1-2.5 m) 992 -> 1128 (+136), detected-no-track 403 -> 343, swallowed 731 -> 701, published static 1414 -> 1392.
Gate counters as expected (smoke 16_w1: kept whole 95%).
Reading: gating the cut turned the scan leaf from +0.3 (V7d) to +1.1 MOTA, with FP, FN and IDSW all down, but only 16/27 windows: below the rule. The one cost left is persons displaced 1-2.5 m (+136, also +82 in V7d). With cuts now rare (5%), the likely source is the fragment join of the on-time leaf (a fragment inside the mask box joins the person and shifts its centre) or the coda_v4 timing profile itself — to be checked on the logs before any new run.
Fragment joins per arm (sum of 3 reps, V7E_DELL_SUMMARY counters): SLG joins many more fragments into the leaf object than B0, e.g. 16_w1 391 vs 1, 10_w1 785 vs 146, 10_w4 406 vs 44 (B0's late leaves are class-only, 2286-6108 per window, so B0 almost never joins). Prime suspect for the +136 displaced persons: a fragment inside the mask box joins the person and shifts the centre. Next check (no run): match the joins to displaced FN rows.
**User decision 14/12: gated cut ADOPTED** ("se vince 16/27 va bene, è giusto il taglio condizionato") for the post-paper line; SLG (sins v4-cutgate 608c0bf) is the new reference for scan-leaf work. Paper stays on paper-v2.

## Displaced persons, V7e (14/12, problem 2) — eval/scripts/analysis/displaced_diag.py -> displaced_diag.{json,md}

Totals reproduce the Dell (B0 992, SLG 1128). The fragment-join hypothesis is NOT supported:
- person boxes > 1.2 m among displaced: B0 87, SLG 59 (fewer); offset along the motion: 205 vs 204 (no lag change);
- +102 of the +136 are OUT of the camera FOV (leaves do not act there); the detector has the person within 1 m in 846 vs 712 cases: the shift is at tracker/publish level;
- concentrated in 16_w1 (463 -> 562) and 10_w2 (395 -> 432); other windows equal.
- 16_w1 / 10_w2: the nearby published box is almost never the person's own track: it is ANOTHER agent's matched track (16_w1 SLG 540 of 572), and the person had been tracked before ('seen'). So 'displaced' here = a person in a group lost its own track (outside the FOV, median 5.3 s after exit in SLG 16_w1) while a neighbour's track is 1-2.5 m away; the cause classifier puts it before 'detected, no track' (403 -> 343 in SLG).
Net person FN B0 4562 -> SLG 4598 (+36, +0.8%). Next: why a group member's track ends after FOV exit more often in SLG (track end events of those ids, 16_w1); tracker log event types on 16_w1 r1 show no obvious difference.

### Following the lost tracks on 16_w1 (14/12) — eval/scripts/analysis/lost_group_tracks.py -> lost_group_tracks.{json,md}; track_jitter_v7e.py
- Displaced on 16_w1 per rep: B0 149/160/154, SLG 186/190/186: real (+30-40 per rep), yet SLG still has fewer total errors on 16_w1 (-97/-26/-34).
- Episodes (person matched to its own track, then unmatched out of FOV): B0 265, SLG 270, same; ~80% the track is briefly absent and the person is re-acquired by the SAME track (226/244 vs 231/249), median 2 ticks (0.2 s). SLG episodes are slightly longer: 848 -> 945 unmatched ticks.
- Detector at those ticks: own person-sized detection 299 -> 399 (+100); shared with another person 168 -> 162; none 310 -> 308. So not merges and not missing detections: the track misses its own clean detection for 1-3 ticks.
- Track's last position vs that detection: B0 median 0.01 / p75 0.33 / p90 1.08 m; SLG 0.19 / 1.13 / 1.95 m: in SLG the track is further from the person when it misses.
- Centre jitter of matched person tracks (scan to scan): identical (median 0.055 m, p90 0.135; all 9 windows 0.063/0.164 vs 0.064/0.170): no spurious-velocity effect from the leaf.
Open: why the SLG track sits >1 m from its person in those moments (velocity at FOV exit? class gates?). Size: +36 person FN of 26 538 rows overall; low priority vs latency (problem 1).

### The slide, shown (14/12) — video_lost_track.py -> video_person18_16w1.mp4; plot_lost_episode.py, plot_lost_points.py, exit_class_v7e.py
- On 16_w1 the whole displaced excess is ONE person: person 18 (B0 130, SLG 255 rows over 3 reps; person 17, who walks 1 m beside it, 39 -> 18). 10_w2 (+37) not yet looked at.
- Person 18 is in the camera FOV only 11.0-15.9 s, partly visible (detector boxes 0.55-0.9 m tall). Both arms give it track #1897 at 15.5 s.
  B0: the tracker classifies #1897 'person' (late leaf, depth-leaf-direct) and keeps it published until 24.2 s, then #2280.
  SLG: the detector labels the object on time 5 times (ACCEPTED), but the tracker never logs a person classification for #1897; out of the FOV the track flickers and ends ~18.5 s. From 18.7 to 21.8 s no own track (the nearest published box is person 17's at 1.2-1.3 m -> 'displaced'); then a new track #2004 that drifts onto an unannotated LOW object moving 0.7 m beside the person (LiDAR points near the ground), and is counted displaced once > 1 m.
- Not systematic: over all 9 windows, person tracks classified at FOV exit B0 63/69 (91%), SLG 65/69 (94%); kept 2 s later 71% both.
Open: why the tracker did not classify #1897 in SLG although the detector labelled it 5 times (votes below N_D? labels landed on detections associated to other tracks?).
Why #1897 was not classified in SLG (16_w1 r1, leaf/tracker events in bag time):
- SLG: person 18's first track #1696 is classified at 11.8 s (on-time leaves 11.7-12.1); #1696 ends ~14.8 s and #1897 takes over at ~15.5 s; on-time leaves on the person at 14.9-15.4 s, but no classification of #1897 before the FOV exit (15.9 s). No class is carried from #1696 to #1897.
- B0: a late leaf reaches the tracker at 15.4 s and classifies #1897 'person' via depth-leaf-direct (hits=29) just before the exit.
So: a 3D identity switch 1 s before the FOV exit lost the class; B0 caught it by a late leaf at the last moment. One person only (user 14/12: acceptable). Link with ByteTrack (future): the person's 2D ByteTrack id was likely the same across #1696 -> #1897 and could carry the class across the 3D switch.
