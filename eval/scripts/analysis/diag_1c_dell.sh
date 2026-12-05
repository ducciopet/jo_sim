#!/bin/bash
# Step-1c diagnosis on the DELL (user OK 5/12 in the laptop session). SCORING ONLY on the NC and B0 runs of 5/12 already on
# the NAS: no SINS run, nothing deleted or overwritten on the NAS. Question: why does 1c (late leaf absorbs without cut) help
# seq 10 (+3.2 MOTA) but hurt seq 0 (-2.9) and seq 16 (-1.8)? Hypothesis H1: the refit box of a late leaf swallows a
# NEIGHBOURING agent (person+bike, person+person, person+car) -> one box for two agents -> FN + IDSW in crowds/bike lanes.
# If H1 holds, the candidate fix is "absorb only pieces that are static / within the mask's own depth range"; if not, 1c
# stays rejected and the diagnosis goes to the paper as a negative result.
#   1) per window and class: B0 vs NC (mean of 3 reps) of covered / one_good / fragmented / swallowed  (existing detq JSONs)
#   2) multi-agent boxes (multi_agent_boxes.py): detections containing >= 2 annotated agents, by class pair, B0 vs NC
#   3) per-window e3 error split (rq_cmp delta per window) is already in REPORT_3dec.txt; here fp_split on 16_w1 too
#   4) NC late-leaf counters per window (absorb-only)
# Writes eval/results/dev/shapemem_dell/DIAG_1c.txt and copies it to the NAS scores/.
set -u
cd ~/Desktop/jo_sim_sins
export NASROOT=${NASROOT:-/mnt/konstanz/datasets_SINS}
N=$NASROOT/derived/sins_final/dev/shapemem_dell2/coda; CW=$NASROOT/derived/coda_windows
O=eval/results/dev/shapemem_dell2; D=$O/diag1c; mkdir -p $D; REP=$O/DIAG_1c.txt; : > $REP
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
cw() { [[ $1 == *_* ]] && echo coda$1 || echo coda0_$1; }
bag() { local d=$N/$1/$2_r$3; [ -f $d/selected.json ] && grep -q '"rerun"' $d/selected.json && d=${d}_rerun; ls -d $d/*_v2_$(cw $2) 2>/dev/null | head -1; }
cd eval/scripts/analysis
echo "== 1) det_quality per window, NC - B0 (mean of 3 reps; points)" | tee -a ../../../$REP
python3 - ../../../$O/detq >> ../../../$REP <<'PY'
import json, glob, sys, statistics as st
d = sys.argv[1]
W = "w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1".split()
M = ('covered', 'one_good', 'fragmented', 'swallowed')
for w in W:
    for key in ('person|in', 'person|out', 'bike|all', 'vehicle|in', 'vehicle|out'):
        v = {}
        for a in ('B0', 'NC'):
            L = [json.load(open(f)) for f in sorted(glob.glob(f'{d}/{a}_{w}_r[123].json'))]
            L = [j[key] for j in L if key in j and j[key]['n'] > 0]
            if L: v[a] = {m: st.mean(j[m] for j in L) for m in M} | {'n': L[0]['n']}
        if len(v) == 2:
            print(f'{w:6s} {key:11s} n={v["B0"]["n"]:5d} ' + '  '.join(f'{m} {v["B0"][m]:5.1f}->{v["NC"][m]:5.1f} ({v["NC"][m]-v["B0"][m]:+5.1f})' for m in M))
PY
echo "== 2) multi-agent boxes (>= 2 annotated agents inside one detection), per seq, B0 vs NC" | tee -a ../../../$REP
for a in B0 NC; do for k in 1 2 3; do for w in $W; do b=$(bag $a $w $k); [ -n "$b" ] || continue; c=$(cw $w)
  python3 multi_agent_boxes.py --run $b --gt $CW/${c}_gt.csv --out ../../../$D/${a}_${w}_r$k.json >/dev/null 2>>../../../$D/err.log &
  while [ $(jobs -r | wc -l) -ge 6 ]; do sleep 1; done; done; done; done; wait
for s in "0:w[123]" "10:10_w*" "16:16_w1"; do for a in B0 NC; do
  echo "seq ${s%%:*} $a: $(python3 multi_agent_boxes.py --pool ../../../$D/${a}_${s#*:}_r*.json)" >> ../../../$REP; done; done
echo "== 3) FP split 16_w1 (B0 vs NC)" | tee -a ../../../$REP
for a in B0 NC; do for k in 1 2 3; do b=$(bag $a 16_w1 $k); [ -n "$b" ] || continue
  python3 fp_split.py --run $b --gt $CW/coda16_w1_gt.csv --odom $CW/coda16_w1_odom --out ../../../$D/fps_${a}_16_w1_r$k.json >/dev/null 2>>../../../$D/err.log & done; done; wait
python3 - ../../../$D >> ../../../$REP <<'PY'
import json, glob, sys, collections
for a in ('B0', 'NC'):
    S = collections.Counter(); n = 0
    for f in glob.glob(f'{sys.argv[1]}/fps_{a}_16_w1_r*.json'):
        n += 1
        for k, v in json.load(open(f)).items():
            if isinstance(v, (int, float)): S[k] += v
    print(a, '16_w1', f'({n} runs)', dict(S))
PY
grep -A3 "^seq 0\|^seq 10" ../../../$O/REPORT_3dec.txt | grep -E "^(B0|NC) seq" >> ../../../$REP 2>/dev/null
echo "== 4) NC late-leaf counters per window (r1, last log line)" | tee -a ../../../$REP
for w in $W; do b=$(bag NC $w 1); [ -n "$b" ] && echo "$w: $(grep -h 'fused leaves:' ${b}_logs/det.log | tail -1 | sed 's/.*late leaves/late leaves/')" >> ../../../$REP; done
cd ../../..
[ -s $D/err.log ] && { echo "-- errors:"; tail -5 $D/err.log; } >> $REP
mkdir -p $NASROOT/derived/sins_final/dev/shapemem_dell2/scores && cp -r $REP $D $NASROOT/derived/sins_final/dev/shapemem_dell2/scores/
echo "DIAG 1c DONE $(date '+%d/%m %T')" | tee -a $REP
