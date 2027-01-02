cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; O=$HOME/sins_scratch/flreplay; X=$HOME/sins_scratch/codaown; D=eval/results/dev/followed_owner_2jan; A=""
for a in off YO YHO; do x=""; for r in PDoff1 PDoff2 PDoff3 CWon1 CWon2 CWon3 NLoff1 NLoff2 NLoff3 NLon1 NLon2 NLon3; do x="$x,$O/ab12/${r}_forelab_moving/bag_$a"; done; A="$A $a=${x#,}"; done
bash $S/mv/ev.sh "python3 eval/scripts/forelab/stops_score.py moving $D/stops.json $A" > $D/stops.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/nobody_boxes.py $A" > $D/nobody.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/walking_people.py $A" > $D/walking.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/analysis/free_scans_score.py $X off,YO,YHO $D/coda_scores.json" > $D/coda_scores.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/analysis/pd_through_class_score.py $X off,YO,YHO" > $D/coda_pd.txt 2>&1 & wait
head -50 $D/{stops,nobody,walking,coda_scores,coda_pd}.txt
