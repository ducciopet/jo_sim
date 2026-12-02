"""Join fovexit events (lost after FOV exit) with tracker [lifecycle] spawn lines: why the lost track rejected the detection."""
import json, re, sys, collections
ev = json.loads(open(sys.argv[1]).read().strip().splitlines()[-1])['events']
spawns = []
for l in open(sys.argv[2], errors='ignore'):
    m = re.search(r"\[lifecycle\] spawn #(\d+) t=([\d.]+) det_class='([^']*)' size=([\d.]+)x([\d.]+) at \(([-\d.]+),([-\d.]+)\)(.*)", l)
    if not m: continue
    near = re.findall(r"#(\d+) hits=\d+ conf=(\d) spd=([\d.]+) d=([\d.]+) cls='([^']*)' size=([\d.]+)x([\d.]+) base=([\d.]+)x([\d.]+) why=(\w+)", m.group(8))
    spawns.append((float(m.group(2)), int(m.group(1)), m.group(3), float(m.group(4)), float(m.group(5)), near))
why = collections.Counter(); per_event = []
for e in ev:
    if not e['lost'] or e['alive_after'] < 0: continue
    tid = int(e['tid'].split('_')[1]); rs = []
    for t, sid, dc, sx, sy, near in spawns:
        if e['exit'] - 0.05 <= t <= e['exit'] + e['alive_after'] + 0.05:
            for n in near:
                if int(n[0]) == tid: rs.append((round(t - e['exit'], 1), n[9], n[4], f"det {sx:.1f}x{sy:.1f}", f"track {n[5]}x{n[6]}", f"base {n[7]}x{n[8]}", f"spd {n[2]}", f"d {n[3]}"))
    first = rs[0][1] if rs else 'no_spawn_nearby'
    why[first] += 1; per_event.append((e['tid'], e['alive_after'], rs[:3]))
print(json.dumps(dict(first_reason=why, examples=per_event[:8])))
