#!/bin/bash
# After chain_classrec36_aw.sh, in the evaluation container, from the repository root: scores, then the boxes on a class in memory (class_looks.py) of each arm on dev and unseen windows
D=$1/derived; O=eval/results/dev/classrec36_aw; R=$D/sins_final/dev/classrec36_aw/coda
python3 eval/scripts/final/classrec36_score.py $D $O > $O.txt; mv $O.txt $O/score.txt
for a in BA CR; do
  WINDOWS="0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1" python3 eval/scripts/analysis/class_looks.py $R/$a $a $O $O/looks_dev_$a.csv.gz > $O/looks_dev_$a.txt 2>&1 &
  WINDOWS="2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3" python3 eval/scripts/analysis/class_looks.py $R/$a $a $O $O/looks_unseen_$a.csv.gz > $O/looks_unseen_$a.txt 2>&1 &
done; wait
