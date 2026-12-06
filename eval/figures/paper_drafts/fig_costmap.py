#!/usr/bin/env python3
"""fig:costmap (6/12/2026, laptop session). Velocity-aware costmap, ILLUSTRATION (not an experiment, user 6/12).
SYNTHETIC scene (the real lab frames are too cluttered to read at column width): robot at the origin heading +x, a walking
person (D, 1.2 m/s, crossing from left to right of the robot's way) and a standing person (PD, 0 m/s), person boxes
0.5 x 0.5 m as SINS publishes them, no static obstacles.
The costmap is computed OFFLINE by a line-by-line Python port of the layers configured on the robot
(jo_navigation/config/nav2_local.yaml local_costmap: obstacle layer from the scan with D/PD points removed, as the robot's
/velodyne_points_filtered; jo_sim::DynamicObstacleLayer, jo_navigation/src/dynamic_obstacle_layer.cpp updateCosts with
the yaml parameters; nav2 InflationLayer, cost_scaling_factor 3.0, inflation_radius 1.2, robot_radius 0.52).
The path is a grid Dijkstra on this costmap (cost-weighted, lethal/inscribed cells blocked) to a goal behind the walker,
standing in for the Nav2 planner; it is not a Nav2 run.  usage: fig_costmap.py [stamp_ns]"""
import sys, math, heapq, numpy as np
from pathlib import Path
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from rosbags.highlevel import AnyReader
BAG = Path(__file__).resolve().parents[3] / 'bags/fig_leaves/run_v2'
ST = int(sys.argv[1]) if len(sys.argv) > 1 else 1789044583038133248
RES, PAD = 0.05, 0.15                                           # nav2_local.yaml
VK, RK, LK, RISK, RISK_MIN, VTH = 3.0, 0.5, 0.2, 252, 120, 0.2   # dynamic_obstacle_layer (nav2_local.yaml)
KSC, RINF, RROB = 3.0, 1.2, 0.52                                 # inflation layer, robot radius
def stamp(m): return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
class O:  # minimal stand-in for jo_msgs/Obstacle
    def __init__(s, x, y, vx, vy, status):
        s.pose = type('p', (), {'position': type('q', (), {'x': x, 'y': y})()})(); s.size = type('z', (), {'x': 0.5, 'y': 0.5})()
        s.twist = type('t', (), {'linear': type('v', (), {'x': vx, 'y': vy})()})(); s.status = status
rx, ry, ryaw = 0.0, 0.0, 0.0
obs = [O(3.2, 0.7, 0.0, -1.2, 1), O(4.6, -2.6, 0.0, 0.0, 2)]
P = np.zeros((0, 3))
# grid around the robot
W = 8.4; x0, y0 = rx - 1.0, ry - W / 2; n = int(W / RES)
X, Y = np.meshgrid(x0 + (np.arange(n) + .5) * RES, y0 + (np.arange(n) + .5) * RES)
cost = np.zeros((n, n), np.int32)
# obstacle layer: scan points 0.1-2.0 m, minus points of D/PD tracks (filtered cloud)
keep = (P[:, 2] > 0.1) & (P[:, 2] < 2.0)
for o in obs:
    hx, hy = o.size.x / 2 + 0.2, o.size.y / 2 + 0.2
    keep &= ~((abs(P[:, 0] - o.pose.position.x) <= hx) & (abs(P[:, 1] - o.pose.position.y) <= hy))
ij = ((P[keep, 1] - y0) / RES).astype(int), ((P[keep, 0] - x0) / RES).astype(int)
ok = (ij[0] >= 0) & (ij[0] < n) & (ij[1] >= 0) & (ij[1] < n); cost[ij[0][ok], ij[1][ok]] = 254
# dynamic obstacle layer (port of updateCosts)
for o in obs:
    ox, oy = o.pose.position.x, o.pose.position.y; hx, hy = o.size.x / 2 + PAD, o.size.y / 2 + PAD
    vx, vy = o.twist.linear.x, o.twist.linear.y; sp = math.hypot(vx, vy); dyn = sp > VTH
    vi, ri, li = (sp * VK, sp * RK, sp * LK) if dyn else (0, 0, 0)
    h = math.atan2(vy, vx); dx, dy = X - ox, Y - oy
    u, v = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
    box = (abs(dx) <= max(hx, RES)) & (abs(dy) <= max(hy, RES)); cost[box] = 254
    if not dyn: continue
    su = np.where(u >= 0, max(hx + vi, RES), max(hx + ri, RES)); nd = (u / su) ** 2 + (v / max(hy + li, RES)) ** 2
    m = (nd <= 1) & ~box
    c = RISK_MIN + ((RISK - RISK_MIN) * np.maximum(0, 1 - nd) * np.where(u >= 0, 1.0, 0.35)).astype(int)
    cost[m] = np.maximum(cost[m], np.clip(c, RISK_MIN, RISK)[m])
# inflation layer around lethal cells
from scipy.ndimage import distance_transform_edt
d = distance_transform_edt(cost < 254) * RES
infl = np.where(d <= RROB, 253, np.where(d <= RINF, (252 * np.exp(-KSC * (d - RROB))).astype(int), 0)); infl[cost >= 254] = 254
cost = np.maximum(cost, infl)
# path: Dijkstra, cells >= 253 blocked, step cost 1 + 3 * cost / 252
walker = max(obs, key=lambda o: math.hypot(o.twist.linear.x, o.twist.linear.y))
start = (int((ry - y0) / RES), int((rx - x0) / RES))
g = np.array([6.8, 0.0])
goal = (int((g[1] - y0) / RES), int((g[0] - x0) / RES))
dist = {start: 0.0}; prev = {}; pq = [(0.0, start)]
while pq:
    dc, s = heapq.heappop(pq)
    if s == goal: break
    if dc > dist[s]: continue
    for di, dj in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
        t = (s[0]+di, s[1]+dj)
        if not (0 <= t[0] < n and 0 <= t[1] < n) or (cost[t] >= 253 and t != start): continue
        nd2 = dc + math.hypot(di, dj) * (1 + 3 * cost[t] / 252)
        if nd2 < dist.get(t, 1e18): dist[t] = nd2; prev[t] = s; heapq.heappush(pq, (nd2, t))
path = [goal]
while path[-1] in prev: path.append(prev[path[-1]])
path = np.array(path[::-1]) * RES + [y0 + RES / 2, x0 + RES / 2] if goal in prev else None
plt.rcParams.update({'font.size': 8, 'font.family': 'sans-serif'})
fig, ax = plt.subplots(figsize=(3.35, 3.0))
ax.imshow(np.ma.masked_equal(cost, 0), origin='lower', extent=(x0, x0 + W, y0, y0 + W), cmap='magma_r', vmin=0, vmax=254)
for o in obs:
    sp = math.hypot(o.twist.linear.x, o.twist.linear.y)
    if sp > VTH: ax.arrow(o.pose.position.x, o.pose.position.y, o.twist.linear.x * 0.6, o.twist.linear.y * 0.6, width=0.04, color='tab:cyan', length_includes_head=True)
    ax.text(o.pose.position.x + 0.3, o.pose.position.y + 0.35, 'D' if o.status == 1 else 'PD', fontsize=8, color="w")
ax.add_patch(plt.Circle((rx, ry), RROB, fill=False, ec='tab:green', lw=1.2))
ax.plot([rx, rx + 0.6 * math.cos(ryaw)], [ry, ry + 0.6 * math.sin(ryaw)], color='tab:green', lw=1.2)
if path is not None: ax.plot(path[:, 1], path[:, 0], color='tab:green', lw=1.4, ls='--')
ax.plot(*g, marker='*', color='tab:green', ms=8)
ax.set_xticks([]); ax.set_yticks([]); ax.set_aspect('equal')
ax.plot([x0 + 0.3, x0 + 1.3], [y0 + 0.3] * 2, 'k-', lw=1.2); ax.text(x0 + 0.8, y0 + 0.45, '1 m', ha='center', fontsize=7)
fig.tight_layout(pad=0.2); out = Path(__file__).with_suffix('')
fig.savefig(str(out) + '.pdf'); fig.savefig(str(out) + '.png', dpi=220)
print([(o.status, round(math.hypot(o.twist.linear.x, o.twist.linear.y), 2), round(o.pose.position.x - rx, 1), round(o.pose.position.y - ry, 1)) for o in obs], 'path', path is not None)
