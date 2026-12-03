# Where FP (track_footprint_assoc_margin) added false positives (fp_split.py, e3 'full', 3 reps pooled)

The totals equal the official e3 FP counts.

| seq | arm | FP | displaced | duplicate | left | never | agent not scored |
|---|---|---|---|---|---|---|---|
| 0 | B0 | 767 | 30 | 115 | 24 | 449 | 149 |
| 0 | FP | 1163 | 16 | 85 | 220 | 702 | 140 |
| 10 | B0 | 3159 | 420 | 359 | 428 | 1393 | 559 |
| 10 | FP | 4247 | 512 | 631 | 651 | 1646 | 807 |

Increase FP - B0:
- seq 0 (+396): left +196, never +253.
- seq 10 (+1088): duplicate +272, never +253, near unscored agents +248, left +223, displaced +92.

Reading:
- Boxes where no agent ever was ("never", clutter kept alive) and boxes that outlived an agent that had moved on or gone ("left") grow about equally.
- On seq 10, extra boxes on agents already matched ("duplicate", pieces counted as separate tracks) also grow.
- A shape memory therefore needs, from its first version:
  - memory only from classed in-FOV views, plus surface fit, against "never";
  - release on motion, plus the see-through check, against "left";
  - merging the pieces into one detection, against "duplicate".
