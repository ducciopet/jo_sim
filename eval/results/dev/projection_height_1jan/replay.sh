# ForeLab moving, 12 recordings, 6 at a time; then CODa 18 windows, 3 at a time
cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; O=$HOME/sins_scratch/flreplay; D=eval/results/dev/projection_height_1jan; OLD="PDoff1 PDoff2 PDoff3 CWon1 CWon2 CWon3"; NEW="NLoff1 NLoff2 NLoff3 NLon1 NLon2 NLon3"
for G in "$OLD" "$NEW"; do for r in $G; do nice bash $O/go9.sh ${r}_forelab_moving > $O/ab9_$r.out 2>&1 & sleep 1; done; wait; done; cat $O/ab9_*.out
for r in $OLD $NEW; do cmp $O/ab9/${r}_forelab_moving/off.csv $O/ab8/${r}_forelab_moving/off.csv && echo "$r off identical"; echo "$r $(grep -h 'too tall' $O/ab9/${r}_forelab_moving/H.log | tail -1 | sed 's/.*projection://')"; done
b(){ x=""; for r in $2; do x="$x,$O/ab9/${r}_forelab_moving/$1"; done; echo ${x#,}; }
for g in all new; do R="$OLD $NEW"; [ $g = new ] && R="$NEW"; A="off=$(b bag_off "$R") H=$(b bag_H "$R")"
bash $S/mv/ev.sh "python3 eval/scripts/forelab/stops_score.py moving $D/stops_$g.json $A" > $D/stops_$g.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/nobody_boxes.py $A" > $D/nobody_$g.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/walking_people.py $A" > $D/walking_$g.txt 2>&1 & wait; done
for g in all new; do for f in stops nobody walking; do echo "== $f $g"; head -45 $D/${f}_$g.txt; done; done
