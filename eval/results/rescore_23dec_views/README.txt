23/12/2026, LOQ. Scoring only, no new runs. Source: rescore_23dec/joint (e4). Script: rescore_views.py, then tables_views.py
(tables_views.txt / .json with per-window and per-sequence values, ablation_views.json).
Corrections, identical for every method:
 - coda2_w3 is scored on the 185 stamps that are not already in coda2_w2 (65 were scored twice). This also drops 13.6 s without
   any annotation inside coda2_w3 (137 grid frames), where every prediction counted as a false positive. The second effect is the
   larger one: side/coda2_w3_gap_only keeps the 65 stamps and drops only the gap.
 - coda0_w2: the 'Horse' (a statue) is an ignored region.
Views: e3 (still agents outside the camera view ignored), pdprev (scored when previously observable), all360 (all scored); /test =
official CODa testing frames; state360 = state view with --pd-everywhere. On JRDB the three views are identical (in_fov is True on every row).
*_all in the states: precision denominator with the unmatched predictions of that state too.
NOT corrected: coda12_w1 has a 10.1 s gap of the same kind (100 of 300 grid frames); its effect is in side/coda12_w1_no_gap.
Not redone with these corrections: velocity, per class, persistence, pd_on_moving (still in rescore_23dec).
animal_classes.txt: dog / cat / horse in the saved outputs. The map runs hold no detections, so they cannot be counted.
Superseded by ../rescore_23dec_final (coda12_w1 corrected too, event metrics added).
