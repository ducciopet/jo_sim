"""Survival after camera-FOV exit per arm, class group and still/moving (Kaplan-Meier, censored at sequence end / 40 m).
usage: ab_summary.py <dir with <ARM>_<seq>.json>"""
import json, sys, glob, os, collections
def km(ev, T):
    s = 1.0
    times = sorted(set(e['alive'] for e in ev if e['lost'] and e['alive'] <= T))
    for t in times:
        at_risk = sum(1 for e in ev if (e['alive'] if e['lost'] else e['censor']) >= t)
        d = sum(1 for e in ev if e['lost'] and e['alive'] == t)
        if at_risk: s *= 1 - d / at_risk
    return s
R = collections.defaultdict(list)
for f in sorted(g for g in glob.glob(os.path.join(sys.argv[1], '*.json')) if not g.endswith('summary.json')):
    arm = os.path.basename(f).split('_')[0]
    try: d = json.load(open(f))
    except Exception: print('bad', f); continue
    for e in d['events']:
        R[(arm, e['grp'], 'still' if e['still'] else 'moving')].append(e)
        R[(arm, 'all', 'all')].append(e)
out = {}
for k in sorted(R):
    ev = R[k]; out['|'.join(k)] = dict(n=len(ev), S1=round(km(ev, 1), 2), S2=round(km(ev, 2), 2), S5=round(km(ev, 5), 2))
    print(f"{k[0]:4s} {k[1]:8s} {k[2]:7s} n={len(ev):4d}  S(1s)={km(ev,1):.2f}  S(2s)={km(ev,2):.2f}  S(5s)={km(ev,5):.2f}")
json.dump(out, open(os.path.join(sys.argv[1], 'summary.json'), 'w'), indent=1)
