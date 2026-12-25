cd /tmp/claude-1000/s/993982150894/scratchpad; . up/env.sh; export STRIDE=2
go() { DROP=$3 SSB=$S/up/b/ss SSX="-p sampling_by_position:=$4" dk $S/up/rep.sh $N/${1}_r1/BH_v2_coda$1 $1 $2 & }
for w in $@; do go $w off_d0 0 false; go $w off_d2 2 false; go $w pos_d0 0 true; go $w pos_d2 2 true; wait; done
