# HOTA for the n/a baseline cells, CODa dev + exposed 11/12 (e3, merged; 9/12)

Script: eval/scripts/analysis/hota_baselines_9dec.py (coda_eval.py with each original JSON's stored args, outputs from the NAS,
pooled with make_final_tables.pooled(); a rescore counts only if fp/fn/idsw/num_gt equal the original in every window).

| split | method | MOTA | IDF1 | HOTA | DetA | AssA | note |
|---|---|---|---|---|---|---|---|
| dev | EMMC (control) | 57.5 | 71.3 | **62.0** | 52.8 | 73.0 | reproduces the table (62.0) |
| exposed 11/12 | EMMC (control) | 71.4 | 74.1 | **61.0** | 60.9 | 61.2 | reproduces the table (61.0) |
| dev | EagerMOT 1 cam | 52.1 | 67.7 | **59.9** | 49.4 | 72.7 | NAS baselines_out/eagermot_lab_laptop; 9/9 identical |
| exposed 11/12 | EagerMOT 1 cam | 48.1 | 61.2 | **55.2** | 46.9 | 65.2 | same source; 6/6 identical |
| dev | CenterPoint CODa + SimpleTrack | 52.1 | 72.9 | n/a | | | outputs not on this PC nor the NAS |
| exposed 11/12 | CenterPoint CODa + SimpleTrack | 58.0 | 75.3 | n/a | | | idem |
| dev | DeepFusionMOT | 19.2 | 32.8 | n/a | | | idem |
| exposed 11/12 | DeepFusionMOT | 35.6 | 50.0 | n/a | | | idem |
| exposed 11/12 | LV-DOT | 0.0 | 0.1 | n/a | | | outputs not available; 251 TP of 9957 GT (4 windows publish nothing): DetA <= 2.5 |

MOTA (and IDF1) of all 7 rows recomputed from the original JSONs: equal to the table.
Searched: NAS derived/baselines_out, derived/baselines_ext/{deepfusionmot,unimt_coda,lvdot,eagermot} (only seq 2/3/18 copies for
DFM/ST; LV-DOT only coda16 and lab), claude_handoff, local home. The ST/DFM/LV-DOT dev+11/12 outputs were made on the laptop
(bags/unimt_out, bags/deepfusionmot_out, bags/lvdot_out).
