#!/usr/bin/env python3
"""coda_eval.py unchanged, with the loaded + clustered predictions of the point-output baselines (Dynablox, M-detector) cached
on disk (load_dynamic_points is deterministic and takes minutes; every view of a run reuses it). Env CODA_EVAL_CACHE = dir."""
import hashlib, os, pickle, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import coda_eval as C   # noqa: E402
orig, D = C.load_dynamic_points, Path(os.environ['CODA_EVAL_CACHE'])


def cached(run, topic, min_points):
    st = Path(run).stat(); f = D / (hashlib.md5(f'{Path(run).resolve()}|{topic}|{min_points}|{st.st_size}'.encode()).hexdigest() + '.pkl')
    if f.exists(): return pickle.load(open(f, 'rb'))
    p = orig(run, topic, min_points=min_points); D.mkdir(parents=True, exist_ok=True); t = f.with_suffix(f'.{os.getpid()}'); pickle.dump(p, open(t, 'wb')); t.rename(f)
    return p


C.load_dynamic_points = cached
C.main()
