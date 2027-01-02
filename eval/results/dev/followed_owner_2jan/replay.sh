# ForeLab moving, 12 recordings, 6 at a time; then CODa 18 windows, 3 at a time; then the scores
cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; O=$HOME/sins_scratch/flreplay; X=$HOME/sins_scratch/codaown; D=eval/results/dev/followed_owner_2jan; OLD="PDoff1 PDoff2 PDoff3 CWon1 CWon2 CWon3"; NEW="NLoff1 NLoff2 NLoff3 NLon1 NLon2 NLon3"
for G in "$OLD" "$NEW"; do for r in $G; do nice bash $O/go12.sh ${r}_forelab_moving > $O/ab12_$r.out 2>&1 & sleep 1; done; wait; done; cat $O/ab12_*.out
for r in $OLD $NEW; do cmp $O/ab9/${r}_forelab_moving/off.csv $O/ab12/${r}_forelab_moving/off.csv && echo "$r off identical"; done
NP=3 nice bash $X/go.sh 0_t1 0_t2 0_t3 10_t1 10_t2 10_t3 10_t4 10_t5 16_t1 2_t1 2_t2 2_t3 2_t4 3_t1 3_t2 18_t1 18_t2 18_t3 > $X/go.out 2>&1
