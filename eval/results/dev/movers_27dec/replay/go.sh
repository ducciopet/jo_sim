# go.sh <out> <window[=run dir]> ... : replays of coda_v17sp r1 (timing27_aw), 3 at a time
S=/tmp/claude-1000/s/993982150894/scratchpad; D=$HOME/datasets_SINS; O=$1; shift; mkdir -p $O; cd ~/Desktop/jo_sim_sins; export O S D
one() { w=$1; c=$w; [[ $c == *_* ]] || c=0_$c; r=$D/derived/sins_final/dev/timing27_aw/coda/SP/${w}_r1; [ -d ${r}_rerun ] && grep -q rerun $r/selected.json 2>/dev/null && r=${r}_rerun; r=${RUN:-$r/SP_v2_coda$c}
 C="[front_camera, stereo_camera]"; grep -q '"n_color": 0' $D/derived/coda_windows/coda${c}_gt.json && C="[stereo_camera]"
 docker run --rm --network none -e HOME_DS=$D -v jo_sim_sins_ros_install:/home/ros/local_install:ro -v jo_sim_sins_ros_build:/home/ros/build:ro -v $S:$S -v $D:$D:ro -v $PWD/bags:$PWD/bags:ro -v $PWD/jo_msgs:/home/ros/src/jo_msgs:ro --entrypoint bash jo-sim_sins:latest $S/mv/rep.sh $r $c "$C" $O; echo "$c $(cat $O/$c/points.log | tail -1)"; }
export -f one; printf '%s\n' "$@" | xargs -P ${J:-3} -I{} bash -c 'one {}'
