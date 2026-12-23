#!/usr/bin/env python3
"""Dog / cat / horse in saved SINS outputs: 2D detections per camera, tracker classes, published obstacle classes. One line per
run that has any; totals per group. usage: count_animal_classes.py <root> [...] (every folder with a metadata.yaml below)"""
import collections, sys
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import get_types_from_msg
A = {'dog', 'cat', 'horse'}
for root in sys.argv[1:]:
    n = 0; topics = collections.Counter(); hits = 0; ids = collections.Counter(); err = 0
    for m in sorted(Path(root).rglob('metadata.yaml')):
        p = m.parent
        if any(x.startswith('_failed') for x in p.parts): continue
        n += 1; c = collections.Counter()
        try:
            with AnyReader([p]) as r:
                cs = [x for x in r.connections if x.msgtype in ('vision_msgs/msg/Detection2DArray', 'vision_msgs/msg/Detection3DArray') or x.topic.endswith('tracked_dynamic_obstacles')]
                for x in {x.topic for x in cs}: topics[x] += 1
                for x, _, raw in r.messages(cs):
                    low = bytes(raw).lower()
                    if not any(a.encode() in low for a in A): 
                        if ids['sampled'] < 20 and 'Detection2D' in x.msgtype:
                            for d in r.deserialize(raw, x.msgtype).detections:
                                for h in d.results: ids['sampled'] += 1; ids[str(h.hypothesis.class_id)] += 1
                        continue
                    if x.topic.endswith('tracked_dynamic_obstacles'):
                        for a in A: c[x.topic, a] += low.count(a.encode() + b'\0')
                        continue
                    for d in r.deserialize(raw, x.msgtype).detections:
                        for h in d.results:
                            k = str(h.hypothesis.class_id).lower()
                            if k in A: c[x.topic, k] += 1
        except Exception as e: err += 1; print('ERR', p, repr(e)[:120])
        c = {k: v for k, v in c.items() if v}
        if c: hits += 1; print('  ', p.name, c)
    print(f'{root}: runs {n}, with animals {hits}, errors {err}; topics {dict(topics)}; 2D class_id sample {dict(ids)}', flush=True)
