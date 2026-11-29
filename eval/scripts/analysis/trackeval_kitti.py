#!/usr/bin/env python3
# Layout (29/11): <root>/gt/kitti/kitti_2d_box_train/{label_02/<seq>.txt -> datasets_SINS/KITTI_tracking/training/label_02, evaluate_tracking.seqmap.training: "<seq> empty 000000 <n images>"}
# <root>/trackers/kitti/kitti_2d_box_train/<v>_r<k>/data/<seq>.txt -> the selected run (selected.json) of sins_to_kitti output. TrackEval: JonathonLuiten/TrackEval 12c8791b, venv ~/.venvs/trackeval (numpy, scipy).
# usage: trackeval_kitti.py <root> <out.json>
import sys, numpy as np
for a, b in (('float', float), ('int', int), ('bool', bool)):
    if not hasattr(np, a): setattr(np, a, b)
sys.path.insert(0, '/home/punk-opc/src/TrackEval')
import trackeval
S = sys.argv[1]
ec = trackeval.Evaluator.get_default_eval_config(); ec.update(USE_PARALLEL=True, NUM_PARALLEL_CORES=4, PRINT_RESULTS=False, PRINT_CONFIG=False, TIME_PROGRESS=False, OUTPUT_DETAILED=False, PLOT_CURVES=False)
dc = trackeval.datasets.Kitti2DBox.get_default_dataset_config(); dc.update(GT_FOLDER=f'{S}/gt/kitti/kitti_2d_box_train', TRACKERS_FOLDER=f'{S}/trackers/kitti/kitti_2d_box_train', SPLIT_TO_EVAL='training', CLASSES_TO_EVAL=['car', 'pedestrian'])
ev = trackeval.Evaluator(ec)
res, msg = ev.evaluate([trackeval.datasets.Kitti2DBox(dc)], [trackeval.metrics.HOTA(), trackeval.metrics.CLEAR(), trackeval.metrics.Identity()])
import json
out = {}
for tr, r in res['Kitti2DBox'].items():
    for c in ('car', 'pedestrian'):
        m = r['COMBINED_SEQ'][c]
        out.setdefault(tr, {})[c] = dict(HOTA=100 * float(np.mean(m['HOTA']['HOTA'])), DetA=100 * float(np.mean(m['HOTA']['DetA'])), AssA=100 * float(np.mean(m['HOTA']['AssA'])),
                                          MOTA=100 * float(m['CLEAR']['MOTA']), IDSW=int(m['CLEAR']['IDSW']), IDF1=100 * float(m['Identity']['IDF1']),
                                          Recall=100 * float(m['CLEAR']['CLR_Re']), Prec=100 * float(m['CLEAR']['CLR_Pr']))
json.dump(out, open(sys.argv[2], 'w'), indent=1); print(json.dumps(out, indent=0))
