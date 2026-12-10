# score one smoke arm on 10_w1: e3 MOTA/FP/FN/IDSW, state F1 D/PD, det_quality person/vehicle in/out
cd /home/duccio/Desktop/jo_sim_sins; a=$1; S=bags/coda; O=/tmp/claude-1000/-home-duccio-Desktop-jo-sim-sins/6b5f28fe-4bd1-41ab-95fb-b1ee18ac2c62/scratchpad/sl
B="--run $S/runs/SM_${a}_v2_coda10_w1 --gt $S/coda10_w1_gt.csv --odom $S/coda10_w1_odom"
[ -f $O/e3_$a.json ] || python3 eval/coda_eval.py --ignore-undefined --frames all $B --out $O/e3_$a.json >/dev/null 2>&1
[ -f $O/state_$a.json ] || python3 eval/coda_eval.py --ignore-undefined --state-buffer 0.5 --frames all $B --out $O/state_$a.json >/dev/null 2>&1
[ -f $O/dq_$a.json ] || python3 eval/scripts/analysis/det_quality.py --run $S/runs/SM_${a}_v2_coda10_w1 --gt $S/coda10_w1_gt.csv --out $O/dq_$a.json > /dev/null 2>&1
python3 - $a $O <<'P'
import json,sys
a,O=sys.argv[1:]
m=json.load(open(f'{O}/e3_{a}.json'))['metrics']['full']; C=json.load(open(f'{O}/state_{a}.json'))['metrics']['full']['confusion']
f1=[]
for c in ('dynamic','potentially_dynamic'):
    tp=C.get(c,{}).get(c,0); row=sum(C.get(c,{}).values()); col=sum(C.get(g,{}).get(c,0) for g in C); pr=tp/col if col else 0; rc=tp/row if row else 0
    f1.append(200*pr*rc/(pr+rc) if pr+rc else 0)
d=json.load(open(f'{O}/dq_{a}.json'))
print('%-4s MOTA %5.1f FP %4d FN %4d IDSW %3d | F1 D %.1f PD %.1f | frag%% pers in %.1f out %.1f, veh in %.1f out %.1f | one_good veh in %.1f out %.1f'%(a,100*(1-(m['fp']+m['fn']+m['idsw'])/m['num_gt']),m['fp'],m['fn'],m['idsw'],f1[0],f1[1],
 d['person|in']['fragmented'],d['person|out']['fragmented'],d['vehicle|in']['fragmented'],d['vehicle|out']['fragmented'],d['vehicle|in']['one_good'],d['vehicle|out']['one_good']))
P
