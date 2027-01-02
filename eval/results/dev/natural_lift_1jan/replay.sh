# ForeLab
# in container: rep3.sh <run>: three copies of the new tracker, off, R, RH, on the same recorded messages
O=/fl; S=$SCR; R=/bagsfl/runs/$1; o=$O/ab8/$1; rm -rf $o; mkdir -p $o
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$S/occ/cdds.xml HOME=/tmp
python3 $S/mv/replay_points.py $R /bagsfl/forelab_moving $O/calib.json /tmp/in > $o/points.log 2>&1 || { cat $o/points.log; exit 1; }
P=""; T() { n=$1; shift; $O/tracker_lift --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/lab_v29off/tracker.yaml -p use_sim_time:=true -p "camera_names:=[front_camera]" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -p track_points_by_box:=true -p track_debug_csv:=$o/$n.csv "$@" -r /sins/tracker/tracks:=/$n/tracks -r /sins/tracker/tracks_markers:=/$n/markers -r /perception/tracked_dynamic_obstacles:=/$n/tracked_dynamic_obstacles > $o/$n.log 2>&1 & P="$P $!"; }
T off; T L -p track_disocclusion_natural_lift:=true; T RHL -p track_return_not_where_stood:=true -p track_class_doubt_low_return:=true -p track_disocclusion_natural_lift:=true
sleep 2; for n in off L RHL; do ros2 bag record --use-sim-time -o $o/bag_$n -s mcap /$n/tracks /$n/tracked_dynamic_obstacles > $o/rec_$n 2>&1 & eval r_$n=$!; done; sleep 3
ros2 bag play -i /tmp/in -i /bagsfl/forelab_moving --clock 1000 --rate 3 --topics /sins/dbscan_detector/fused/detections3d /sins/dbscan_detector/fused/points_by_box /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /front_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; for r in $r_off $r_L $r_RHL; do pkill -TERM -P $r; kill -TERM $r; done; for i in $(seq 40); do [ -e $o/bag_off/metadata.yaml ] && [ -e $o/bag_L/metadata.yaml ] && [ -e $o/bag_RHL/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 $O/ab8; echo "$1 done $(wc -l < $o/off.csv) $(wc -l < $o/L.csv) $(wc -l < $o/RHL.csv)"
cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; O=$HOME/sins_scratch/flreplay; D=eval/results/dev/natural_lift_1jan; R="PDoff1 PDoff2 PDoff3 CWon1 CWon2 CWon3"
for r in $R; do nice bash $O/go8.sh ${r}_forelab_moving > $O/ab8_$r.out 2>&1 & sleep 1; done; sleep 60; uptime; free -g | sed -n 2p; wait; cat $O/ab8_*.out
for r in $R; do cmp $O/ab8/${r}_forelab_moving/off.csv $O/ab3/${r}_forelab_moving/off.csv && echo "$r off identical"; for a in off L RHL; do echo -n "$a scans $(cut -d, -f1 $O/ab8/${r}_forelab_moving/$a.csv | sort -u | wc -l) "; done; echo; done
b(){ x=""; for r in $R; do x="$x,$O/ab8/${r}_forelab_moving/$1"; done; echo ${x#,}; }; A="off=$(b bag_off) L=$(b bag_L) RHL=$(b bag_RHL)"
bash $S/mv/ev.sh "python3 eval/scripts/forelab/stops_score.py moving $D/stops.json $A" > $D/stops.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/nobody_boxes.py $A" > $D/nobody.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/walking_people.py $A" > $D/walking.txt 2>&1 &
bash $S/mv/ev.sh "python3 eval/scripts/forelab/pd_on_nobody.py off=$(b off.csv) L=$(b L.csv) RHL=$(b RHL.csv)" > $D/pd_on_nobody.txt 2>&1 &
wait; for f in stops nobody walking pd_on_nobody; do echo "== $f"; head -45 $D/$f.txt; done
for r in $R; do for a in L RHL; do echo "$r $a $(grep -h 'return:' $O/ab8/${r}_forelab_moving/$a.log | tail -1 | sed 's/.*return://')"; done; done
# CODa
S=/tmp/claude-1000/s/993982150894/scratchpad; W=$1; C=$2; o=/out/$W; H=$HOME_DS/derived; D=$H/$3/derived/coda_windows; RR=$H/sins_final/dev/inputs36_aw/coda/IB
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST CYCLONEDDS_URI=file://$S/occ/cdds.xml HOME=/tmp; rm -rf $o; mkdir -p $o; X=$D/coda${W}_stereo; [[ $W == 10_* ]] && X=${X}_tc; P=""
python3 $S/pose/make1.py $RR/${W}_r1/IB_v2_coda$W $RR/${W}_r1/IB_v2_coda$W $D/coda$W $D/coda${W}_gt.json /tmp/in > $o/make.log 2>&1 || exit 1
T() { $2 --ros-args -r __node:=tracker_node --params-file $S/sins_occ/cfg/$3/tracker.yaml -p use_sim_time:=true $4 -p "camera_names:=$C" -p yolo2d_topic_template:=/yolo_seg_track/{camera}/detections -r /sins/dbscan_detector/fused/detections3d:=/in_none/det -r /sins/dbscan_detector/fused/points_by_box:=/in_none/pts -r /sins/tracker/tracks:=/$1/tracks -r /sins/tracker/tracks_markers:=/$1/markers -r /perception/tracked_dynamic_obstacles:=/$1/obstacles > $o/$1.log 2>&1 & P="$P $!"; }
T off /out/tracker_lift coda_v26io "-p track_debug_csv:=$o/off.csv"; T L /out/tracker_lift coda_v26io "-p track_disocclusion_natural_lift:=true -p track_debug_csv:=$o/L.csv"; T RHL /out/tracker_lift coda_v26io "-p track_return_not_where_stood:=true -p track_class_doubt_low_return:=true -p track_disocclusion_natural_lift:=true -p track_debug_csv:=$o/RHL.csv"
$S/occ/b/preprocessing_node --ros-args --params-file $S/sins_occ/cfg/coda_v26io/preprocessing.yaml -p use_sim_time:=true -p calibration_enabled:=false -p "camera_names:=$C" > $o/pp.log 2>&1 & P="$P $!"
sleep 3; setsid ros2 bag record --use-sim-time -o $o/bag -s mcap $(for k in off L RHL; do echo /$k/obstacles /$k/tracks; done) > $o/rec 2>&1 & r=$!; sleep 3
timeout -k 3 150 ros2 bag play -i /tmp/in -i $D/coda$W -i $X --clock 1000 --topics /velodyne_points /in_none/det /in_none/pts /tf /tf_static /odometry/filtered /yolo_seg_track/front_camera/detections /yolo_seg_track/stereo_camera/detections /front_camera/camera/color/camera_info /stereo_camera/camera/color/camera_info > $o/play 2>&1
sleep 1; kill -TERM $r; for i in $(seq 30); do [ -e $o/bag/metadata.yaml ] && break; sleep 0.5; done; kill -INT $P; sleep 1; chown -R 1000:1000 /out/$W
cd ~/Desktop/jo_sim_sins; S=/tmp/claude-1000/s/993982150894/scratchpad; D=$HOME/datasets_SINS
one() { w=$1; c="[stereo_camera]"; case $w in 0_*|10_*) c="[front_camera, stereo_camera]";; esac
docker run --rm --network none -e HOME_DS=$D -v jo_sim_sins_ros_install:/home/ros/local_install:ro -v jo_sim_sins_ros_build:/home/ros/build:ro -v $S:$S:ro -v /home/duccio/sins_scratch/codalift2:/out -v $D:$D:ro -v $PWD/jo_msgs:/home/ros/src/jo_msgs:ro --entrypoint bash jo-sim_sins:latest /out/rep.sh $w "$c" inputs30_root; tail -1 /home/duccio/sins_scratch/codalift2/$w/make.log; }
export -f one; export S D; printf '%s\n' "$@" | xargs -P ${NP:-5} -I{} bash -c 'one {}'
