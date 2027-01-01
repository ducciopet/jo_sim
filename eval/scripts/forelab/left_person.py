#!/usr/bin/env python3
"""How a track with class person ends on nobody, ForeLab moving, tracker log + recorded object boxes. Every PD row on nobody (> 1 m from every annotated person) of a track once on a person (< 0.5 m) is given to the event at which the track last left a person:
return = first box after an absence (> 0.25 s), split by whether an object box already stood there (within 0.3 m, in at least half of the scans of the 2 s before the absence in which the track's own box was > 0.5 m away; fewer than 5 such scans = not testable) and by the height against the track's own median of its last second on the person; slide = scan after scan, without an absence.
usage (evaluation container): left_person.py <run name>=<csv> ..."""
import sys, runpy; from pathlib import Path; from multiprocessing import Pool; A = sys.argv[1:]; sys.argv = ['x', '/dev/null']
H = runpy.run_path(str(Path(__file__).with_name('return_evidence.py')), run_name='lib'); M, boxes, np, pd = H['M'], H['boxes'], H['np'], H['pd']
def one(z):
    r, p = z; B = boxes(r); bt = np.array(sorted(B)); L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy confirmed matched cls status fov sx sy sz'.split()); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); f = M['frames'] / 1e9
    k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); ok = abs(f[k] - L.t.values) < .06
    L['d'] = [np.hypot(*(M['allp'][M['frames'][j]] - (u, v)).T).min() if o else np.nan for j, o, u, v in zip(k, ok, L.ox, L.oy)]; out = []
    for i, g in L.groupby('id'):
        bad = ((g.confirmed == 1) & g.status.astype(str).str.startswith('potentia') & (g.d > 1)).values
        if not bad.any(): continue
        on = np.flatnonzero((g.d < .5).values); t = g.t.values; x = g[['ox', 'oy']].values
        for b in np.flatnonzero(bad):
            j = np.searchsorted(on, b) - 1
            if j < 0: out.append((r[:6], i, 'never on a person before', '-', '-', -1)); continue
            a = on[j]; c = a + 1; gaps = np.flatnonzero(np.diff(t[a:b + 1]) > .25)
            # the step at which the distance from the person first passes 0.5 m
            how = 'return' if t[c] - t[a] > .25 else 'slide'; w = (t[:c] > t[a] - 1); hr = g.sz.values[c] / np.median(g.sz.values[:c][w]); e = s = 0
            for q in np.flatnonzero(t[:c] > t[a] - 2):
                if np.hypot(*(x[q] - x[c])) <= .5: continue
                m = np.abs(bt - t[q]).argmin(); d = B[bt[m]]; e += 1; s += len(d) > 0 and np.hypot(*(d - x[c]).T).min() < .3
            out.append((r[:6], i, how, 'not testable' if e < 5 else 'stood there' if s >= .5 * e else 'not there', 'under half the height' if hr < .5 else 'half or more', a))
    return pd.DataFrame(out, columns='run id how stood height a'.split())
if __name__ == '__main__':
    with Pool(6) as P: D = pd.concat(P.map(one, [a.split('=') for a in A], chunksize=1))
    q = D.groupby(['how', 'stood', 'height']); print(pd.DataFrame({'PD rows on nobody': q.size(), 'events': D.drop_duplicates(['run', 'id', 'a']).groupby(['how', 'stood', 'height']).size()}).to_string()); print('sum', len(D), '(rows by the box centre)')
