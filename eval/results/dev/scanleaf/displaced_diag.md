# Displaced persons, V7e B0 vs SLG (e3, 9 dev windows x 3 reps, summed)

Runs: NAS derived/sins_final/dev/cutgate_dell/coda/{B0,SLG}/<w>_r<k>/ (sins 608c0bf, CODa dev x3). e3 view with the config of the
S2 finals (eval/results/final_v2/coda/e3/S2_w1.json), same matching and cause order as person_misses.py; for every displaced person
row (no swallow, published D/PD centre 1-2.5 m away) the nearest such published box is described:
  big       box long side > 1.2 m (a person box grown by a joined piece / merged neighbour)
  along     |offset projected on the GT velocity| > |lateral| and GT speed > 0.3 m/s (track ahead/behind the person: timing/lag)
  det_off   the nearest fused detection (detector output) is itself 1-2.5 m away, none within 1 m (displaced already in the detector)
  in_fov    GT row in the camera FOV (where leaves act)

| arm | displaced | in FOV | box > 1.2 m | along motion | detector already displaced | detector within 1 m (tracker shifted it) |
|---|---|---|---|---|---|---|
| B0 | 992 | 428 | 87 | 205 | 280 | 712 |
| SLG | 1128 | 462 | 59 | 204 | 282 | 846 |

| window | B0 displaced | SLG displaced |
|---|---|---|
| w1 | 0 | 0 |
| w2 | 19 | 20 |
| w3 | 18 | 18 |
| 10_w1 | 1 | 2 |
| 10_w2 | 395 | 432 |
| 10_w3 | 0 | 0 |
| 10_w4 | 93 | 91 |
| 10_w5 | 3 | 3 |
| 16_w1 | 463 | 562 |
