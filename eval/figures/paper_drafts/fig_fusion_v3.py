#!/usr/bin/env python3
"""fig:fusion v3 (3/12/2026, laptop session). Top-view schematic of how SINS merges per-sensor boxes.

Every box is the minimum-area rectangle of its own drawn points (as sins::computeObb, yaw only), so a box always reaches
its points at its edges. The SINS row is not drawn by hand: it is COMPUTED from the input points by a 2D re-implementation
of the paper-v2 rules (sins 220a266, CODa v2 profile):
  phase 1  mutual best match between sensors: footprint IoU (footprints inflated 0.05 m) >= 0.2, each the other's best
  phase 2  nesting: intersection / smaller footprint >= 0.8 (no inflation), with evidence = the child brings a sensor the
           parent lacks OR its points are within 0.4 m of the parent's; one child -> absorbed; >= 2 mutually disjoint
           children (footprint IoU < 0.1) -> the parent is replaced by them, its points go to the nearest child box
  leaf     a YOLO leaf (on time) refines the object it overlaps most: other unclaimed objects with >= 50% (and >= 8) of their
           points inside the leaf box + 0.10 m are absorbed, then the object is cut to the points inside that box and the
           rest is re-clustered
Row 2 merges every box that overlaps another (footprints inflated 0.05 m as in phase 1, transitively), to show what each rule prevents or adds.
Output: fig_fusion_v3.pdf / .png next to this script. Height overlap is ignored (all objects share the ground).
"""
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly
from shapely.geometry import Polygon, MultiPoint, Point
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

RNG = np.random.default_rng(7)
MARGIN, IOU_MATCH, NEST, ATTACH, CHILD_OV, Z_MATCH, Z_NEST = 0.05, 0.2, 0.8, 0.4, 0.1, 0.3, 0.6
LEAF_MARGIN, LEAF_IN, MIN_PTS = 0.10, 0.5, 8

def rect(pts):
    """box of the points as sins::computeObb (cluster_obb.hpp:124, yaw only): yaw = principal axis of the horizontal
    covariance, extents = min/max of the points along that axis and its normal -> Polygon"""
    P = np.asarray(pts, float); c = P.mean(0); C = np.cov((P - c).T)
    yaw = 0.5 * np.arctan2(2 * C[0, 1], C[0, 0] - C[1, 1])
    R = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    Q = (P - c) @ R; lo, hi = Q.min(0), Q.max(0)
    hi = np.maximum(hi, lo + 0.04)
    corners = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]]) @ R.T + c
    return Polygon(corners)

def iou(a, b, m=0.0):
    a, b = (a.buffer(m, join_style=2), b.buffer(m, join_style=2)) if m else (a, b)
    i = a.intersection(b).area
    return i / (a.area + b.area - i) if i > 0 else 0.0

class Box:
    def __init__(self, pts, src, z=(0.0, 1.7)):   # src: set of sensors {'L'}, {'D'}; z: height range above the floor [m]
        self.pts, self.src, self.z = np.asarray(pts, float), set(src), tuple(z)
        self.poly = rect(self.pts)

def merged(boxes):
    return Box(np.vstack([b.pts for b in boxes]), set().union(*[b.src for b in boxes]),
               (min(b.z[0] for b in boxes), max(b.z[1] for b in boxes)))

def zfrac(a, b, ref):   # height overlap of a and b divided by the height of ref (box_fusion.hpp zOverlapFraction / obbNested)
    ov = min(a.z[1], b.z[1]) - max(a.z[0], b.z[0]); return ov / max(ref.z[1] - ref.z[0], 1e-6)

def phase1(boxes):
    """mutual best match between boxes of different sensors (union-find over the mutual pairs)"""
    n = len(boxes)
    M = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            if i != j and boxes[i].src != boxes[j].src:
                small = boxes[i] if boxes[i].z[1] - boxes[i].z[0] <= boxes[j].z[1] - boxes[j].z[0] else boxes[j]
                if zfrac(boxes[i], boxes[j], small) < Z_MATCH: continue          # height overlap of the shorter box >= 0.3
                M[i, j] = iou(boxes[i].poly, boxes[j].poly, MARGIN)
    adj = np.zeros((n, n), int)
    for i in range(n):
        for s in {'L', 'D'} - boxes[i].src:
            cand = [j for j in range(n) if boxes[j].src == {s}]
            if not cand: continue
            j = max(cand, key=lambda j: M[i, j])
            if M[i, j] < IOU_MATCH: continue
            back = [k for k in range(n) if boxes[k].src == boxes[i].src]
            if max(back, key=lambda k: M[j, k]) == i: adj[i, j] = adj[j, i] = 1
    _, lab = connected_components(adj, directed=False)
    return [merged([boxes[k] for k in range(n) if lab[k] == c]) for c in sorted(set(lab))]

def phase2(groups):
    g = len(groups)
    parent = [-1] * g
    for c in range(g):
        best = 0.0
        for p in range(g):
            if p == c or groups[p].poly.area <= groups[c].poly.area * 1.02: continue
            cont = groups[c].poly.intersection(groups[p].poly).area / groups[c].poly.area
            if cont < NEST or cont <= best: continue
            if zfrac(groups[c], groups[p], groups[c]) < Z_NEST: continue          # >= 60% of the child's height inside
            new_src = bool(groups[c].src - groups[p].src)
            d = cKDTree(groups[p].pts).query(groups[c].pts)[0].min()
            if not new_src and d > ATTACH: continue
            best, parent[c] = cont, p
    def resolve(i):
        kids = [x for c in range(g) if parent[c] == i for x in resolve(c)]
        if not kids: return [groups[i]]
        disjoint = len(kids) >= 2 and all(iou(kids[a].poly, kids[b].poly) < CHILD_OV
                                          for a in range(len(kids)) for b in range(a + 1, len(kids)))
        if disjoint:   # over-merged parent: its points go to the nearest child box
            near = [[] for _ in kids]
            for q in groups[i].pts:
                near[int(np.argmin([k.poly.distance(Point(q)) for k in kids]))].append(q)
            return [merged([k, Box(nr, groups[i].src, k.z)]) if nr else k for k, nr in zip(kids, near)]
        return [merged([groups[i]] + kids)]
    return [x for i in range(g) if parent[i] < 0 for x in resolve(i)]

def dbscan(pts, eps=0.35, minp=3):
    t = cKDTree(pts); lab = -np.ones(len(pts), int); c = 0
    for i in range(len(pts)):
        if lab[i] >= 0: continue
        nb = t.query_ball_point(pts[i], eps)
        if len(nb) < minp: continue
        lab[i] = c; stack = list(nb)
        while stack:
            j = stack.pop()
            if lab[j] < 0:
                lab[j] = c
                nj = t.query_ball_point(pts[j], eps)
                if len(nj) >= minp: stack += nj
        c += 1
    return [pts[lab == k] for k in range(c)]

def leaf_refine(objs, leaf):
    lp = leaf.buffer(LEAF_MARGIN, join_style=2)
    inside = lambda q: lp.covers(Point(q))
    best = max(range(len(objs)), key=lambda k: iou(objs[k].poly, leaf))
    absorb = [k for k in range(len(objs)) if k != best and
              (n := sum(inside(q) for q in objs[k].pts)) >= MIN_PTS and n >= LEAF_IN * len(objs[k].pts)]
    allp = np.vstack([objs[best].pts] + [objs[k].pts for k in absorb])
    keep = np.array([inside(q) for q in allp])
    src = set().union(*[objs[k].src for k in [best] + absorb])
    zz = (min(objs[k].z[0] for k in [best] + absorb), max(objs[k].z[1] for k in [best] + absorb))
    out = [Box(allp[keep], src, zz)] + [Box(c, src, zz) for c in dbscan(allp[~keep])]
    return out + [o for k, o in enumerate(objs) if k != best and k not in absorb], absorb

def naive(boxes):
    n = len(boxes)
    adj = np.array([[i != j and iou(boxes[i].poly, boxes[j].poly, MARGIN) > 0 for j in range(n)] for i in range(n)], int)
    _, lab = connected_components(adj, directed=False)
    return [merged([boxes[k] for k in range(n) if lab[k] == c]) for c in sorted(set(lab))]

# ---------------- scenes (metres, top view; the sensor is below each panel) ----------------
def arc(cx, cy, rx, ry, n, a0=200, a1=340, noise=0.015):
    t = np.radians(np.linspace(a0, a1, n))
    return np.c_[cx + rx * np.cos(t), cy + ry * np.sin(t)] + RNG.normal(0, noise, (n, 2))

def blob(cx, cy, sx, sy, n):
    return np.c_[RNG.uniform(cx - sx, cx + sx, n), RNG.uniform(cy - sy, cy + sy, n)]

def line(p0, p1, n, noise=0.012):
    t = np.linspace(0, 1, n)[:, None]
    return np.asarray(p0) + t * (np.subtract(p1, p0)) + RNG.normal(0, noise, (n, 2))

def person(cx, cy, n=16, k=1.0):   # LiDAR on a person from above: two rings at slightly different depths on the near side
    return np.vstack([arc(cx, cy, 0.24 * k, 0.17 * k, n // 2), arc(cx, cy + 0.06 * k, 0.2 * k, 0.13 * k, n // 2)])

# (a) two people 0.3 m apart, both seen by the LiDAR and by the depth camera. The depth boxes sit 0.15 m to the right of the
#     LiDAR ones (a small extrinsic or timing offset), so the left person's depth box also overlaps the right person's LiDAR
#     box: merging every overlap would chain all four boxes into one object; the mutual best match pairs them correctly.
A = [Box(person(0.0, 0.0), 'L', (0.0, 1.75)), Box(person(0.72, 0.02), 'L', (0.0, 1.7)),
     Box(blob(0.2, -0.02, 0.22, 0.15, 40), 'D', (0.2, 1.7)), Box(blob(0.92, 0.0, 0.22, 0.15, 40), 'D', (0.2, 1.65))]
# (b) an L-shaped LiDAR cluster (the corner of a 2 m hedge, so the height test passes and only the evidence decides) with a person standing in its corner, LiDAR only. (A depth box inside
#     a person's box brings a second sensor and is absorbed: in the caption only.)
B = [Box(np.vstack([line((-1.0, 0.0), (1.3, 0.0), 30), line((-1.0, 0.07), (-1.0, 1.25), 16)]), 'L', (0.0, 2.0)),
     Box(person(0.0, 0.85, 22, 1.7), 'L', (0.0, 1.75))]
# (c) two people sitting at the two ends of a low bench: the LiDAR joins people and bench in one cluster; the depth camera
#     sees the two people (each too small for a mutual match with the whole cluster, IoU < 0.2) as two disjoint boxes, so the
#     cluster is replaced by them and the bench points go to the nearest person. (If one child were large enough to be
#     mutually matched to the cluster, the rule would not fire: it is rare by construction.)
C = [Box(np.vstack([person(-1.05, 0.05), person(1.05, 0.05), line((-0.8, -0.14), (0.8, -0.14), 18), line((-0.8, 0.16), (0.8, 0.16), 16)]), 'L', (0.0, 1.3)),
     Box(blob(-1.05, 0.05, 0.21, 0.15, 35), 'D', (0.4, 1.3)), Box(blob(1.05, 0.05, 0.21, 0.15, 35), 'D', (0.4, 1.3))]
RNG = np.random.default_rng(int(__import__('os').environ.get('SEED_D', 3)))
# (d) a parked car seen from above: glass returns nothing, so the LiDAR gives three pieces (hood, roof, trunk) between the
#     windscreen and the rear window; the trunk piece is joined to a pole 0.3 m behind the car. The on-time YOLO leaf is the
#     box of the depth points inside the car's mask.
D = [Box(np.vstack([blob(0.5, 0.85, 0.45, 0.75, 40), line((0.0, 0.1), (0.0, 1.6), 8)]), 'L', (0.3, 1.0)),
     Box(blob(2.15, 0.85, 0.6, 0.7, 45), 'L', (1.15, 1.5)),
     Box(np.vstack([blob(3.6, 0.85, 0.35, 0.75, 35), line((3.98, 0.85), (4.12, 0.85), 3), blob(4.42, 0.85, 0.2, 0.2, 18)]), 'L', (0.0, 2.4))]
LEAF_PTS = blob(1.98, 0.85, 1.98, 0.84, 160)
LEAF = rect(LEAF_PTS)

# ---------------- run the rules ----------------
outA = phase2(phase1(A)); outB = phase2(phase1(B)); outC = phase2(phase1(C))
fusD = phase2(phase1(D)); outD, absD = leaf_refine(fusD, LEAF)
print('a', len(outA), 'b', len(outB), 'c', len(outC), 'd fused', len(fusD), '-> leaf', len(outD), 'absorbed', absD)
assert len(naive(A)) == 1 and len(naive(D)) == 3, 'row 2 does not show the contrast'
assert len(outA) == 2 and len(outB) == 2 and len(outC) == 2 and len(fusD) == 3 and len(outD) == 2, 'scene does not show the rule'
for name, out in (('a', outA), ('b', outB), ('c', outC), ('d', outD)):   # the outputs of every rule are separate objects
    for x in range(len(out)):
        for y in range(x + 1, len(out)):
            ov = out[x].poly.intersection(out[y].poly).area / min(out[x].poly.area, out[y].poly.area)
            assert ov < 0.02 or name == 'b', f'{name}: output boxes overlap ({ov:.2f})'

# ---------------- draw ----------------
mm = 1 / 25.4
plt.rcParams.update({'font.family': 'sans-serif', 'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'], 'font.size': 7.5,
                     'pdf.fonttype': 42})
LID, DEP, NV = '#1F4E79', '#2E8B57', '#8C8C8C'
FILLS = ['#F4B183', '#8E7CC3', '#A9D18E', '#9DC3E6', '#FFD966']
cols = [('(a) mutual match', A, outA), ('(b) nesting', B, outB),
        ('(c) over-merged', C, outC), ('(d) leaf merge', D, outD)]
lims = []
for _, inp, out in cols:
    P = np.vstack([np.asarray(b.poly.exterior.coords) for b in inp + out] + ([np.asarray(LEAF.exterior.coords)] if inp is D else []))
    lo, hi = P.min(0), P.max(0); pad = 0.07 * max(hi - lo); lims.append((lo - pad, hi + pad))
yspan = [h[1] - l[1] for l, h in lims]
wr = [(h[0] - l[0]) / ys for (l, h), ys in zip(lims, yspan)]
W, LEFT = 174 * mm, 0.075
panel_h = (W * (1 - LEFT - 0.005) - 0.05 * W) / sum(wr)
fig, ax = plt.subplots(3, 4, figsize=(W, 3 * panel_h + 0.42), gridspec_kw=dict(width_ratios=wr))

def draw_pts(a, b):
    a.scatter(b.pts[:, 0], b.pts[:, 1], s=6 if 'L' in b.src else 2.5, c=LID if 'L' in b.src else DEP, lw=0, zorder=3)

def draw_box(a, poly, ec, fc='none', ls='-', lw=0.9, z=2, alpha=1.0):
    a.add_patch(MPoly(np.asarray(poly.exterior.coords), closed=True, ec=ec, fc=fc, ls=ls, lw=lw, zorder=z, alpha=alpha))

for c, (title, inp, out) in enumerate(cols):
    a0, a1, a2 = ax[0, c], ax[1, c], ax[2, c]
    if inp is D:
        draw_box(a0, LEAF, 'none', fc='#E4D5F2', lw=0, z=1)
        a0.scatter(LEAF_PTS[:, 0], LEAF_PTS[:, 1], s=2, c='#B28FD6', lw=0, zorder=1.5)
        draw_box(a0, LEAF, '#7030A0', ls=(0, (1, 1.2)), lw=1.0, z=1.6)
    for b in inp:
        draw_pts(a0, b); draw_box(a0, b.poly, LID if b.src == {'L'} else DEP, ls='-' if b.src == {'L'} else (0, (3, 1.6)), z=4)
    for b in naive(inp):
        draw_box(a1, b.poly, NV, fc='#EFEFEF'); a1.scatter(b.pts[:, 0], b.pts[:, 1], s=5, c=NV, lw=0, zorder=3)
    for k, b in enumerate(out):
        draw_box(a2, b.poly, 'none', fc=FILLS[k % len(FILLS)], lw=0); a2.scatter(b.pts[:, 0], b.pts[:, 1], s=3.5, c='#333333', lw=0, zorder=3)
        draw_box(a2, b.poly, '#333333', lw=1.0, z=5)
    lo, hi = lims[c]
    for a in (a0, a1, a2):
        a.set_xlim(lo[0], hi[0]); a.set_ylim(lo[1], hi[1]); a.set_aspect('equal'); a.axis('off')
for r, lab in enumerate(['input', 'overlap\nonly', 'SINS']):
    ax[r, 0].text(-0.06, 0.5, lab, transform=ax[r, 0].transAxes, ha='right', va='center', fontsize=7.5, style='italic', color='#555555')
from matplotlib.lines import Line2D
h = [Line2D([], [], color=LID, marker='o', ms=2.5, lw=0.9, label='LiDAR points / box'),
     Line2D([], [], color=DEP, marker='o', ms=2, lw=0.9, ls=(0, (3, 1.6)), label='depth points / box'),
     Line2D([], [], color='#7030A0', marker='o', ms=2, mfc='#B28FD6', mec='#B28FD6', lw=1.0, ls=(0, (1, 1.2)), label='YOLO leaf points / box')]
H = fig.get_figheight()
fig.legend(handles=h, loc='lower center', ncol=3, frameon=False, fontsize=7.5, bbox_to_anchor=(0.5, 0.0))
fig.subplots_adjust(left=LEFT, right=0.995, top=1 - 0.2 / H, bottom=0.2 / H, wspace=0.05, hspace=0.04)
for c, (title, _, _) in enumerate(cols):
    bb = ax[0, c].get_position(); fig.text((bb.x0 + bb.x1) / 2, 1 - 0.03 / H, title, ha='center', va='top', fontsize=8, fontweight='bold')
d = os.path.dirname(os.path.abspath(__file__))
fig.savefig(os.path.join(d, 'fig_fusion_v3.pdf')); fig.savefig(os.path.join(d, 'fig_fusion_v3.png'), dpi=220)
print('saved', d)
