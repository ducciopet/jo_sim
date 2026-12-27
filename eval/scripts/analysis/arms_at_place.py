"""Published non-static tracks near given places, in several runs: rows, seconds, state, class, size, distance of the nearest annotated agent.
usage (ROS container): arms_at_place.py <gt.csv> <x,y,radius;...> <name=run> ..."""
import sys, numpy as np
sys.argv, A = sys.argv[:1] + [sys.argv[1], sys.argv[3].split('=')[1], sys.argv[3].split('=')[1]], sys.argv
import contextlib, io
with contextlib.redirect_stdout(io.StringIO()): import still_diff as s
for pl in A[2].split(';'):
    x, y, r = map(float, pl.split(',')); print(f'-- ({x:.0f},{y:.0f}) within {r} m')
    for q in A[3:]:
        n, p = q.split('=')
        if p not in globals().setdefault('C', {}): C[p] = s.load(p)
        g = C[p]; g = g[np.hypot(g.x - x, g.y - y) < r]
        print(f'  {n:3}{len(g):4} rows', '' if g.empty else f"{(g.t.min()-s.t0)/1e9:.0f}-{(g.t.max()-s.t0)/1e9:.0f} s ids {g.id.nunique()} {g.st.value_counts().to_dict()} {g.cls.value_counts().to_dict()} size {g.l.median():.1f}x{g.w.median():.1f}x{g.h.median():.1f} nearest agent {g.near.median():.1f} m")
