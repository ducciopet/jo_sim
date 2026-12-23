#!/usr/bin/env python3
"""Vehicle box completion on the PUBLISHED tracks (23/12), causal, output only: the tracker state is never touched.
A vehicle memory (one entry per vehicle, not per track id: one pickup of 10_w1 gets 25-30 ids) keeps the largest box seen within the class
caps. Modes: M  = a parked vehicle is published with its remembered box while a vehicle-class view lies on it; a moving one is extended to the remembered size
away from the robot; other vehicle-class / unclassified, non-dynamic boxes centred inside the published one are joined to it. Never person / bicycle boxes.
 P  = M + a class size (car 4.5x1.8, truck 5.5x2.0, bus 10x2.5 m: fixed beforehand, not tuned) where nothing longer was seen yet.
 Q = P, but the class size only while no side longer than FACE has been seen.   MI / PI / QI = + the vehicle keeps its first published id.
 R / RI = Q / QI with a stricter memory: a size is remembered only when 3 scans agree on it (20%), a parked place when they agree on the pose too (0.5 m, 20 deg) and
  until 3 scans in a row stick out of it; the class size is used only
  behind a face as wide as a vehicle (REAR..FACE, thinner than half its width); smaller fragments are not extended.   J = joining and ids only, boxes unchanged.
 rules (R / RI only, 23/12 second round): U = the views of one vehicle in a scan are united first (union); K = a parked vehicle seen only in a piece inside its last published box keeps that box.   ORACLE = upper bound with the annotated boxes."""
import numpy as np
VEH = ('car', 'truck', 'bus'); CAP = dict(car=(5.5, 2.3), truck=(12., 3.), bus=(14., 3.)); PRIOR = dict(car=(4.5, 1.8), truck=(5.5, 2.0), bus=(10., 2.5))
FORGET, MARGIN, MOVE, FACE = 10.0, 0.5, 0.5, 2.5   # s without a view, m, m/s, m (a longer side cannot be a vehicle's width: its length has been seen)
def loc(px, py, x, y, yaw):
    dx, dy = px - x, py - y; c, s = np.cos(yaw), np.sin(yaw); return c * dx + s * dy, -s * dx + c * dy
def norm(b):   # x y l w yaw with l >= w
    x, y, l, w, a = b; return (x, y, l, w, a) if l >= w else (x, y, w, l, a + np.pi / 2)
def on(b, x, y, m=0.): u, v = loc(x, y, *b[:2], b[4]); return abs(u) <= b[2] / 2 + m and abs(v) <= b[3] / 2 + m
def grow(lo, hi, size, r):   # extend [lo, hi] to size on the side away from the robot coordinate r
    if hi - lo >= size: return lo, hi
    if r < lo: return lo, lo + size
    if r > hi: return hi - size, hi
    m = (lo + hi) / 2; return m - size / 2, m + size / 2
def extend(b, size, rob, axis):
    """visible box b -> box of 'size' whose long side is along 'axis', the visible faces kept."""
    x, y, l, w, a = b; c, s = np.cos(a), np.sin(a); P = np.array([[x + c * i * l / 2 - s * j * w / 2, y + s * i * l / 2 + c * j * w / 2] for i in (-1, 1) for j in (-1, 1)])
    u, v = loc(P[:, 0], P[:, 1], x, y, axis); ru, rv = loc(rob[0], rob[1], x, y, axis); u0, u1 = grow(u.min(), u.max(), size[0], ru); v0, v1 = grow(v.min(), v.max(), size[1], rv)
    U, V = (u0 + u1) / 2, (v0 + v1) / 2; c, s = np.cos(axis), np.sin(axis); return x + c * U - s * V, y + s * U + c * V, u1 - u0, v1 - v0, axis
REAR = 1.4   # m, narrowest vehicle end
def dyaw(a, b): return abs((a - b + np.pi / 2) % np.pi - np.pi / 2)
def agree(a, b): return np.hypot(a[0] - b[0], a[1] - b[1]) <= .5 and dyaw(a[4], b[4]) <= np.radians(20) + 1e-6 and abs(a[2] - b[2]) <= .2 * max(a[2], b[2])
def corners(b): c, s = np.cos(b[4]), np.sin(b[4]); return [(b[0] + c * i * b[2] / 2 - s * j * b[3] / 2, b[1] + s * i * b[2] / 2 + c * j * b[3] / 2) for i in (-1, 1) for j in (-1, 1)]
def strict(e, b, big, cap, moving, rob, vyaw):
    """modes R / RI: published box of entry e from the host view b and the largest view of this scan."""
    V = e.setdefault('views', []); full = e.get('full'); size = e.get('size_full')
    if FACE <= big[2] <= cap[0] and big[3] <= cap[1]:
        V.append(big); del V[:-10]
        if sum(abs(v[2] - big[2]) <= .2 * max(v[2], big[2]) for v in V) >= 3 and (size is None or big[2] * big[3] > size[0] * size[1]): e['size_full'] = size = (big[2], big[3])
        if not moving and sum(agree(big, v) for v in V) >= 3 and (full is None or big[2] * big[3] > full[2] * full[3]): e['full'] = full = big
    if full is not None:   # 3 scans in a row stick out of the remembered place (or it is moving): it left
        e['out'] = 0 if all(on(full, *q, .3) for q in corners(b)) else e.get('out', 0) + 1
        if moving or e['out'] >= 3: e['full'] = full = None; e['out'] = 0
    if full is not None: return full
    if b[2] >= FACE: return extend(b, size, rob, b[4]) if size else b
    if moving: return extend(b, size, rob, vyaw) if size else b
    if REAR <= b[2] and b[3] < .5 * b[2]: return extend(b, size or PRIOR[e['c']], rob, b[4] + np.pi / 2)
    return b
def union(e, L, raw, cap):
    """rule U: one box around the views of one vehicle in this scan, along the axis of its last long view (else of the largest view); None if larger than the class cap."""
    ax = e.get('axis', raw[L[0]][4]); o = raw[L[0]]; P = np.array([q for i in L for q in corners(raw[i])]); u, v = loc(P[:, 0], P[:, 1], o[0], o[1], ax); u0, u1, v0, v1 = u.min(), u.max(), v.min(), v.max()
    if u1 - u0 > cap[0] or v1 - v0 > cap[1]: return None
    U, V = (u0 + u1) / 2, (v0 + v1) / 2; c, s = np.cos(ax), np.sin(ax); return norm((o[0] + c * U - s * V, o[1] + s * U + c * V, u1 - u0, v1 - v0, ax))
def complete(p, odom, mode, rules=''):
    """p: tracks table (one row per track and stamp, column class); odom: [t, x, y, yaw]. Returns the table with completed / joined rows."""
    p = p.reset_index(drop=True); X = p[['x', 'y', 'l', 'w', 'yaw']].to_numpy(float).copy(); ID = p.track_id.to_numpy().copy(); keep = np.ones(len(p), bool); sp = np.hypot(p.vx, p.vy).to_numpy(); dyn = (p.state == 'dynamic').to_numpy(); cls = p['class'].to_numpy(); age = p.score.to_numpy()
    mem = []; tcls = {}; stat = dict(completed=0, joined=0, entries=0)
    for t, I in p.groupby('t_ns', sort=True).indices.items():
        ts = t / 1e9; I = [i for i in I if ID[i] >= 0 and np.isfinite(X[i, 2])]; rob = [np.interp(ts, odom[:, 0], odom[:, c]) for c in (1, 2)]; raw = {i: norm(X[i]) for i in I}; tid = {i: int(p.track_id[i]) for i in I}
        mem = [e for e in mem if ts - e['t'] <= FORGET]
        for i in I:
            if cls[i] in VEH: tcls[tid[i]] = cls[i]
            elif cls[i]: tcls.pop(tid[i], None)
        cand = sorted([i for i in I if tid[i] in tcls and cls[i] in VEH + ('',)], key=lambda i: -raw[i][2] * raw[i][3]); used = {}
        for i in cand:
            b = raw[i]; e = next((e for e in mem if tid[i] in e['ids'] and np.hypot(b[0] - e['pub'][0], b[1] - e['pub'][1]) < CAP[e['c']][0] / 2 + 1), None) or next((e for e in mem if on(e['pub'], b[0], b[1], MARGIN)), None)
            if e is None: e = dict(best=None, size=(0., 0.), c=tcls[tid[i]], ids=set(), pub=b, id=int(ID[i]), t=ts); mem.append(e); stat['entries'] += 1
            e['ids'].add(tid[i]); e['t'] = ts; used.setdefault(id(e), (e, []))[1].append(i)
        for e, L in used.values():
            n = max(L, key=lambda i: (tid[i] == e.get('host'), age[i])); big = raw[L[0]]; e['c'] = tcls[tid[n]]; cap = CAP[e['c']]; moving = dyn[n] and sp[n] > MOVE
            if big[2] <= cap[0] and big[3] <= cap[1] and big[2] * big[3] > e['size'][0] * e['size'][1]: e['size'] = (big[2], big[3]); e['best'] = big
            size = e['size']
            if mode in ('P', 'PI') or (mode in ('Q', 'QI') and size[0] < FACE): size = tuple(max(a, b) for a, b in zip(size, PRIOR[e['c']]))
            b = raw[n]
            if mode == 'J': out = b
            elif mode in ('R', 'RI'):
                gone = []
                if 'U' in rules and len(L) > 1 and all(dyn[i] == dyn[n] for i in L):
                    q = union(e, L, raw, cap)
                    if q is not None: b = big = q; gone = [i for i in L if i != n]
                if big[2] >= FACE: e['axis'] = big[4]
                prev = e['pub']; out = strict(e, b, big, cap, moving, rob, np.arctan2(p.vy[n], p.vx[n]))
                if 'K' in rules and not moving and out is b and b[2] < FACE and 'host' in e and prev[2] >= FACE and all(on(prev, *q, .3) for q in corners(b)): out = prev
                for i in gone: keep[i] = False; stat['joined'] += 1
            elif moving: out = extend(b, size, rob, np.arctan2(p.vy[n], p.vx[n])); e['best'] = None
            elif e['best'] is not None and on(e['best'], b[0], b[1], MARGIN):
                q = e['best']; ax = q[4]
                if q[2] < FACE and mode in ('P', 'PI', 'Q', 'QI') and q[3] < .5 * q[2]: ax += np.pi / 2   # only a face as wide as a rear end: the length lies behind it
                out = extend(q, size, rob if 'rob' not in e or e.get('bq') is not q else e['rob'], ax)
                if e.get('bq') is not q: e['bq'] = q; e['rob'] = rob
            else: out = extend(b, size, rob, b[4]); e['best'] = None
            e['pub'] = out; e['host'] = tid[n]
            if mode != 'J': X[n] = out
            stat['completed'] += mode != 'J' and np.hypot(out[0] - b[0], out[1] - b[1]) > .1
            if mode in ('PI', 'QI', 'MI', 'RI', 'J'): ID[n] = e['id']
            for i in I:
                if i != n and keep[i] and cls[i] in VEH + ('',) and not dyn[i] and on(out, raw[i][0], raw[i][1]): keep[i] = False; stat['joined'] += 1
        # one id per scan: a joined id may still live on another box
        seen = set()
        for i in I:
            if keep[i]:
                if int(ID[i]) in seen: ID[i] = tid[i]
                seen.add(int(ID[i]))
    q = p.copy(); q[['x', 'y', 'l', 'w', 'yaw']] = X; q['track_id'] = ID
    import pandas as pd
    lost = [t for t in np.unique(p.t_ns) if t not in set(q.t_ns[keep])]; q = q[keep]
    if lost: q = pd.concat([q, pd.DataFrame([dict(t_ns=t, track_id=-1) for t in lost])], ignore_index=True)
    return q, stat
