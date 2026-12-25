S=/tmp/claude-1000/s/993982150894/scratchpad
source /opt/ros/jazzy/setup.bash; source /home/ros/local_install/setup.bash 2>/dev/null
mkdir -p $S/up/b; cd $S/up/b; cmake .. -DW=$S/sins_occ -DCMAKE_BUILD_TYPE=Release > cmake.log 2>&1 || tail -20 cmake.log; make -j12 2>&1 | grep -E "error|warning: unused|Built|Error" | head -20; chown -R 1000:1000 $S/up/b
