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
MARGIN, IOU_MATCH, NEST, ATTACH, CHILD_OV = 0.05, 0.2, 0.8, 0.4, 0.1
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
    def __init__(self, pts, src):            # src: set of sensors {'L'}, {'D'}
        self.pts, self.src = np.asarray(pts, float), set(src)
        self.poly = rect(self.pts)

def merged(boxes):
    return Box(np.vstack([b.pts for b in boxes]), set().union(*[b.src for b in boxes]))

def phase1(boxes):
    """mutual best match between boxes of different sensors (union-find over the mutual pairs)"""
    n = len(boxes)
    M = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            if i != j and boxes[i].src != boxes[j].src:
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
            return [merged([k, Box(nr, groups[i].src)]) if nr else k for k, nr in zip(kids, near)]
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
    out = [Box(allp[keep], src)] + [Box(c, src) for c in dbscan(allp[~keep])]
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

# (a) two people 0.45 m apart: LiDAR sees two clusters; the depth box of person 1 also touches person 2
A = [Box(arc(0.0, 0.0, 0.26, 0.16, 12), 'L'), Box(arc(0.95, 0.05, 0.26, 0.16, 12), 'L'),
     Box(np.vstack([blob(0.0, -0.05, 0.27, 0.12, 40), blob(0.62, -0.08, 0.03, 0.08, 6)]), 'D')]
# (b) left: an L-shaped LiDAR cluster (a low wall corner) with a person standing in its notch, LiDAR only;
#     right: a person whose upper body is also seen by the depth camera (a child from another sensor)
B = [Box(np.vstack([line((-1.2, 0.0), (1.6, 0.0), 36), line((-1.2, 0.05), (-1.2, 1.0), 9)]), 'L'),
     Box(arc(0.3, 0.75, 0.25, 0.16, 12), 'L'),
     Box(arc(2.5, 0.55, 0.30, 0.20, 14), 'L'), Box(blob(2.5, 0.49, 0.2, 0.09, 30), 'D')]
# (c) a person next to a parked bicycle: the LiDAR joins them in one cluster, the depth camera separates them
cP = np.vstack([arc(-0.5, 0.0, 0.25, 0.16, 12), line((-0.25, -0.05), (0.15, -0.05), 5), line((0.15, -0.05), (1.75, -0.05), 22)])
C = [Box(cP, 'L'), Box(blob(-0.5, -0.04, 0.2, 0.1, 30), 'D'), Box(blob(1.0, -0.02, 0.7, 0.07, 45), 'D')]
# (d) a parked car seen from its side: the LiDAR returns of the side are split in three pieces (glass and dark paint leave
#     gaps), and the rear piece is joined to a pole 0.3 m behind the car. The YOLO leaf (on time) is the box of the depth
#     points inside the car's mask, so it also covers only the visible side.
D = [Box(np.vstack([line((0, 0), (1.4, 0), 20), line((0, 0.05), (0, 0.35), 4)]), 'L'),
     Box(line((1.75, 0.02), (2.9, 0.02), 15), 'L'),
     Box(np.vstack([line((3.2, 0.0), (4.3, 0.0), 14), line((4.35, 0.0), (4.55, 0.0), 3), blob(4.65, 0.05, 0.07, 0.07, 10)]), 'L')]
LEAF_PTS = np.vstack([blob(2.15, 0.02, 2.15, 0.07, 120), blob(0.04, 0.2, 0.04, 0.17, 12)])
LEAF = rect(LEAF_PTS)

# ---------------- run the rules ----------------
outA = phase2(phase1(A)); outB = phase2(phase1(B)); outC = phase2(phase1(C))
fusD = phase2(phase1(D)); outD, absD = leaf_refine(fusD, LEAF)
print('a', len(outA), 'b', len(outB), 'c', len(outC), 'd fused', len(fusD), '-> leaf', len(outD), 'absorbed', absD)
assert len(outA) == 2 and len(outB) == 3 and len(outC) == 2 and len(fusD) == 3 and len(outD) == 2, 'scene does not show the rule'

# ---------------- draw ----------------
mm = 1 / 25.4
plt.rcParams.update({'font.family': 'sans-serif', 'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'], 'font.size': 7.5,
                     'pdf.fonttype': 42})
LID, DEP, NV = '#1F4E79', '#2E8B57', '#8C8C8C'
FILLS = ['#F4B183', '#B4A7D6', '#A9D18E', '#9DC3E6', '#FFD966']
cols = [('(a) mutual best match', A, outA), ('(b) nesting needs evidence', B, outB),
        ('(c) over-merged parent', C, outC), ('(d) leaf joins the pieces', D, outD)]
fig, ax = plt.subplots(3, 4, figsize=(190 * mm, 92 * mm), gridspec_kw=dict(width_ratios=[1.1, 1.45, 1.3, 2.0]))

def draw_pts(a, b, size=3.5):
    a.scatter(b.pts[:, 0], b.pts[:, 1], s=size if 'L' in b.src else 1.6, c=LID if 'L' in b.src else DEP, lw=0, zorder=3)

def draw_box(a, poly, ec, fc='none', ls='-', lw=0.9, z=2):
    a.add_patch(MPoly(np.asarray(poly.exterior.coords), closed=True, ec=ec, fc=fc, ls=ls, lw=lw, zorder=z))

for c, (title, inp, out) in enumerate(cols):
    a0, a1, a2 = ax[0, c], ax[1, c], ax[2, c]
    for b in inp:
        draw_pts(a0, b); draw_box(a0, b.poly, LID if b.src == {'L'} else DEP, ls='-' if b.src == {'L'} else (0, (3, 1.6)))
    if c == 3:
        a0.scatter(LEAF_PTS[:, 0], LEAF_PTS[:, 1], s=1.2, c='#7030A0', lw=0, zorder=2, alpha=0.6)
        draw_box(a0, LEAF, '#7030A0', ls=(0, (1, 1.2)), lw=1.0, z=4)
    for k, b in enumerate(naive(inp)):
        draw_box(a1, b.poly, NV, fc='#EFEFEF'); a1.scatter(b.pts[:, 0], b.pts[:, 1], s=2.5, c=NV, lw=0, zorder=3)
    for k, b in enumerate(out):
        draw_box(a2, b.poly, '#555555', fc=FILLS[k % len(FILLS)]); a2.scatter(b.pts[:, 0], b.pts[:, 1], s=2.5, c='#333333', lw=0, zorder=3)
    allp = np.vstack([np.asarray(b.poly.exterior.coords) for b in inp + out])
    lo, hi = allp.min(0) - 0.15, allp.max(0) + 0.15
    for a in (a0, a1, a2):
        a.set_xlim(lo[0], hi[0]); a.set_ylim(lo[1], hi[1]); a.set_aspect('equal'); a.axis('off')
for r, lab in enumerate(['input', 'overlap\nonly', 'SINS']):
    ax[r, 0].text(-0.08, 0.5, lab, transform=ax[r, 0].transAxes, ha='right', va='center', fontsize=7.5, style='italic', color='#555555')
# legend
from matplotlib.lines import Line2D
h = [Line2D([], [], color=LID, marker='o', ms=2.5, lw=0.9, label='LiDAR points / box'),
     Line2D([], [], color=DEP, marker='o', ms=2, lw=0.9, ls=(0, (3, 1.6)), label='depth points / box'),
     Line2D([], [], color='#7030A0', lw=1.0, ls=(0, (1, 1.2)), label='YOLO leaf points / box'),
     MPoly([[0, 0]], fc='#F4B183', ec='#555555', lw=0.9, label='output object')]
fig.legend(handles=h, loc='lower center', ncol=4, frameon=False, fontsize=7.5, bbox_to_anchor=(0.5, -0.01))
fig.subplots_adjust(left=0.07, right=0.995, top=0.9, bottom=0.08, wspace=0.08, hspace=0.12)
for c, (title, _, _) in enumerate(cols):
    bb = ax[0, c].get_position(); fig.text((bb.x0 + bb.x1) / 2, 0.965, title, ha='center', va='top', fontsize=8, fontweight='bold')
d = os.path.dirname(os.path.abspath(__file__))
fig.savefig(os.path.join(d, 'fig_fusion_v3.pdf')); fig.savefig(os.path.join(d, 'fig_fusion_v3.png'), dpi=220)
print('saved', d)
