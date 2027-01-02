cd ~/Desktop/jo_sim_sins; O=$HOME/sins_scratch/flreplay; R="PDoff1 PDoff2 PDoff3 CWon1 CWon2 CWon3 NLoff1 NLoff2 NLoff3 NLon1 NLon2 NLon3"; set -- $R
for G in "$1 $2 $3 $4 $5 $6" "$7 $8 $9 ${10} ${11} ${12}"; do for r in $G; do nice bash $O/go13.sh ${r}_forelab_moving > $O/ab13_$r.out 2>&1 & sleep 1; done; wait; done; cat $O/ab13_*.out
for r in $R; do for a in off Y; do cmp <(cut -d, -f1-38 $O/ab13/${r}_forelab_moving/$a.csv) $O/ab11/${r}_forelab_moving/$a.csv && echo "$r $a identical"; done; done
