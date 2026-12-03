#!/bin/bash
# Scoring of the Dell A/Bs of 3/12 (D4 shape memory SM, D5 step 1c NC, both vs the Dell's own B0 x3), SCORING ONLY on runs
# already on the NAS. Written 3/12 by the laptop session, which is off the NAS from 4/12: run on the Dell after NOCUT DONE.
# Writes eval/results/dev/shapemem_dell/REPORT_3dec.txt (+ JSONs). Nothing is deleted or overwritten on the NAS.
#   1) detection quality (det_quality.py, GT within 20 m, in/out of camera FOV) of the FUSED detections: B0, SM, NC per rep;
#      and of the TRACKER output (/sins/tracker/tracks): B0 vs SM (the shape memory acts in the tracker)
#   2) accuracy rule (rq_cmp.py: 19/27 sign test on FP+FN+IDSW, pooled MOTA, sequence veto) SM vs B0 and NC vs B0
#   3) shape-memory kill criterion: FP split on seq 0/10 (fp_split.py), FP and FN of SM <= B0 pooled
#   4) shape-memory activity and cost from det.log ("shape memory: ... ms/tick"), late-leaf counters for NC
# Decision rules (fixed before the results, PLAN_detection_v3.md):
#   NC adopted for the next step only if vehicles in FOV fragmented drop below the B0 range AND persons in FOV stay inside it
#   (fragmented, one_good), then 19/27 + no veto. SM: 19/27 + no veto AND seq 0/10 FP <= B0, FN not worse.
set -u
cd ~/Desktop/jo_sim_sins
export NASROOT=${NASROOT:-/mnt/konstanz/datasets_SINS}
N=$NASROOT/derived/sins_final/dev/shapemem_dell/coda; R=eval/results/dev/shapemem_dell/coda; CW=$NASROOT/derived/coda_windows
O=eval/results/dev/shapemem_dell; mkdir -p $O/detq $O/fp_split; REP=$O/REPORT_3dec.txt; : > $REP
export PATH=$HOME/.venvs/sins_eval/bin:$PATH
W="w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1"
cw() { [[ $1 == *_* ]] && echo coda$1 || echo coda0_$1; }
bag() { local d=$N/$1/$2_r$3; [ -f $d/selected.json ] && grep -q '"rerun"' $d/selected.json && d=${d}_rerun; ls -d $d/*_v2_$(cw $2) 2>/dev/null | head -1; }
echo "== 1) detection quality (fused detections; tracks for B0/SM)" | tee -a $REP
for a in B0 SM NC; do for k in 1 2 3; do for w in $W; do b=$(bag $a $w $k); [ -n "$b" ] || continue; c=$(cw $w)
  python3 eval/scripts/analysis/det_quality.py --run $b --gt $CW/${c}_gt.csv --out $O/detq/${a}_${w}_r$k.json >/dev/null 2>>$O/detq/err.log &
  [ $a != NC ] && python3 eval/scripts/analysis/det_quality.py --run $b --gt $CW/${c}_gt.csv --topic /sins/tracker/tracks --out $O/detq/trk_${a}_${w}_r$k.json >/dev/null 2>>$O/detq/err.log &
  while [ $(jobs -r | wc -l) -ge 6 ]; do sleep 1; done; done; done; done; wait
for pre in "" trk_; do for a in B0 SM NC; do for k in 1 2 3; do ls $O/detq/${pre}${a}_*_r$k.json >/dev/null 2>&1 || continue
  echo "-- ${pre:-det_}$a r$k" >> $REP
  python3 eval/scripts/analysis/det_quality.py --pool $O/detq/${pre}${a}_*_r$k.json | grep -E "^(person|vehicle|bike)\|(in|out)" >> $REP; done; done; done
echo "== 2) accuracy rule" | tee -a $REP
for a in SM NC; do echo "--- $a vs B0" >> $REP; NO=$N RES=$R python3 eval/scripts/analysis/rq_cmp.py B0 $a >> $REP 2>&1; done
echo "== 3) FP split seq 0 / 10 (B0 vs SM, and NC)" | tee -a $REP
for a in B0 SM NC; do for k in 1 2 3; do for w in w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5; do b=$(bag $a $w $k); [ -n "$b" ] || continue; c=$(cw $w)
  python3 eval/scripts/analysis/fp_split.py --run $b --gt $CW/${c}_gt.csv --odom $CW/${c}_odom --out $O/fp_split/${a}_${w}_r$k.json >/dev/null 2>>$O/fp_split/err.log &
  while [ $(jobs -r | wc -l) -ge 6 ]; do sleep 1; done; done; done; done; wait
python3 - "$O/fp_split" >> $REP <<'EOF'
import json, glob, sys, collections
d = sys.argv[1]
for a in ('B0', 'SM', 'NC'):
    for seq, pat in (('0', 'w[123]'), ('10', '10_w*')):
        S = collections.Counter(); n = 0
        for f in glob.glob(f'{d}/{a}_{pat}_r*.json'):
            j = json.load(open(f)); n += 1
            for k, v in j.items():
                if isinstance(v, (int, float)): S[k] += v
        if n: print(a, 'seq', seq, f'({n} runs)', dict(S))
EOF
echo "== 4) shape-memory activity / cost, NC late-leaf counters (last log line per run)" | tee -a $REP
for a in SM NC; do for w in $W; do b=$(bag $a $w 1); [ -n "$b" ] || continue; l=${b}_logs/det.log
  [ $a = SM ] && echo "$a $w: $(grep -h 'shape memory:' $l | tail -1 | sed 's/.*shape memory/shape memory/')" >> $REP
  [ $a = NC ] && echo "$a $w: $(grep -h 'fused leaves:' $l | tail -1 | sed 's/.*late leaves/late leaves/')" >> $REP; done; done
echo "noise floor (laptop, paper-v2, 12 reps): vehicle in fragmented 67.0-72.6 one_good 17.6-25.0; person in fragmented 4.9-6.3 one_good 14.1-14.5" >> $REP
mkdir -p $NASROOT/derived/sins_final/dev/shapemem_dell/scores && cp -r $O/REPORT_3dec.txt $O/detq $O/fp_split $NASROOT/derived/sins_final/dev/shapemem_dell/scores/
echo "SCORE DELL DONE $(date '+%d/%m %T')" | tee -a $REP
