# go.sh <arm> <window> <rep> [tracker args]
S=/tmp/claude-1000/s/993982150894/scratchpad; A=$1; w=$2; k=$3; shift 3; W=$w; [[ $w == w* ]] && W=0_$w; t=V11; [ $k != 1 ] && t=V11r$k
C="[front_camera, stereo_camera]"; grep -q '"n_color": 0' ~/datasets_SINS/derived/coda_windows/coda${W}_gt.json && C="[stereo_camera]"
docker run --rm --network none -e HOME_DS=$HOME/datasets_SINS -v jo_sim_sins_ros_install:/home/ros/local_install:ro -v $S:$S -v $HOME/datasets_SINS:$HOME/datasets_SINS:ro -v $HOME/Desktop/jo_sim_sins/jo_msgs:/home/ros/src/jo_msgs:ro --entrypoint bash jo-sim_sins:latest $S/fv/rep.sh $HOME/datasets_SINS/derived/sins_final/dev/vb10vs11_aw/coda/V11/${w}_r$k/${t}_v2_coda$W $W $A/${w}_r$k "$C" "$@"
