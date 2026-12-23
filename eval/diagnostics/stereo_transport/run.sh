#!/bin/bash
# inside the throwaway container: ARM = A default, B 4 MB receive buffer; suffix L = 10 busy processes
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; cd /home/ros/bags/final_scratch/stereo_net; W=/home/ros/bags/final_scratch/stereo_net/data/coda16_w1
arm=$1; o=$2; [[ $arm == B* ]] && export CYCLONEDDS_URI='<CycloneDDS><Domain id="any"><Internal><SocketReceiveBufferSize min="4MB"/></Internal></Domain></CycloneDDS>'
P=(); if [[ $arm == *L ]]; then for i in $(seq 10); do nice -n 5 python3 -c "while True: pass" & P+=($!); done; fi
/home/ros/bags/final_scratch/stereo_net/cpp/b/sub $o.sub 2> $o.suberr & SUB=$!; P+=($SUB); python3 pub.py $o.pub --ros-args -p use_sim_time:=true -p "camera_names:=['stereo_camera']" > $o.publog 2>&1 & P+=($!)
python3 /home/ros/bags/replay/stereo_depth_node.py --ros-args -p use_sim_time:=true -p camera:=stereo_camera > $o.stereo 2>&1 & P+=($!)
sleep 3; grep -E '^Udp:' /proc/net/snmp > $o.snmp0; true
timeout -s INT -k 3 17 ros2 bag play -i $W -i ${W}_stereo --clock --playback-duration 12 > $o.play 2>&1
sleep 1; grep -E '^Udp:' /proc/net/snmp > $o.snmp1; kill -INT "${P[@]}" 2>/dev/null; sleep 1; kill -9 "${P[@]}" 2>/dev/null
