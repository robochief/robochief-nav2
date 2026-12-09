#!/bin/bash
# One sim run: compare.sh <cpp|py> <scenario> [planner=Spline] [log.npz]
#   cpp = Nav2 + robochief_nav2_trajectory plugins; py = nav2_bridge + wp_follower (robochief-navigation / -ros2-control)
# Isolated: ROS_DOMAIN_ID 78, localhost only. Prints sim_robot.py's JSON lines and the stacks' CPU seconds.
STACK=$1 SC=$2 PLANNER=${3:-Spline} LOG=${4:-}
source /opt/ros/humble/setup.bash
source ${WS:-$HOME/Works/robochief_nav2_ws}/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_LOCALHOST_ONLY=1
C=${CONTROL:-$HOME/Works/robochief_ws/src/robochief-ros2-control}
N=${NAVIGATION:-$HOME/Works/robochief_ws/src/robochief-navigation}
OUT=${OUT:-/tmp/robochief_compare}; mkdir -p $OUT
SIM=$(dirname $(readlink -f $0))/sim_robot.py
PIDS=()
python3 $N/scripts/vicon_obstacles.py --ros-args -p robot_name:=sim -p config:=$N/config/vicon_nav/obstacles.yaml > $OUT/obs.log 2>&1 & PIDS+=($!)
if [ "$STACK" = cpp ]; then
  ros2 launch robochief_nav2_bringup nav2.launch.py planner:=$PLANNER > $OUT/nav2.log 2>&1 & PIDS+=($!)
  PROCS="controller_server planner_server bt_navigator behavior_server"
else
  ( cd $C/scripts && exec python3 wp_follower.py --ros-args -p headless:=true -p nav_stack:=true -p use_vicon:=true \
      -p vicon_pose_topic:=/sim/vicon_pose -p plan_frame:=map -p avoid:=true -p avoid_dispatched:=true \
      -p max_linear_vel:=2.0 -p max_linear_acc:=3.0 -p arena_x_min:=-10.0 -p arena_x_max:=10.0 \
      -p arena_y_min:=-4.6 -p arena_y_max:=6.0 ) > $OUT/follower.log 2>&1 & PIDS+=($!)
  ( cd $N/scripts && exec python3 nav2_bridge.py --ros-args -p pose_topic:=/sim/vicon_pose -p max_linear_vel:=2.0 \
      -p max_linear_acc:=3.0 ) > $OUT/bridge.log 2>&1 & PIDS+=($!)
  ( cd $C/scripts && exec python3 backup.py ) > $OUT/backup.log 2>&1 & PIDS+=($!)   # bt_no_replan.xml's BackUp server
  sleep 2
  /opt/ros/humble/lib/nav2_bt_navigator/bt_navigator --ros-args --params-file $N/config/vicon_nav/nav2.yaml \
    -p default_nav_to_pose_bt_xml:=$N/config/vicon_nav/bt_no_replan.xml \
    -p default_nav_through_poses_bt_xml:=$N/config/vicon_nav/bt_unsupported.xml > $OUT/btnav.log 2>&1 & PIDS+=($!)
  sleep 2
  /opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -p autostart:=true \
    -p "node_names:=[bt_navigator]" > $OUT/lcm.log 2>&1 & PIDS+=($!)
  PROCS="wp_follower.py nav2_bridge.py bt_navigator backup.py"
fi
python3 $SIM $SC --stack $STACK${LOG:+ --log $LOG} 2>&1 | grep -v '^\[' 
for p in $PROCS; do
  pid=$(pgrep -f "$p" | head -1)
  [ -n "$pid" ] && printf '{"cpu": "%s", "seconds": %s}\n' $p $(ps -o cputimes= -p $pid 2>/dev/null || ps -o times= -p $pid)
done
pkill -INT -P $$ 2>/dev/null; kill ${PIDS[@]} 2>/dev/null; sleep 2
for p in $PROCS vicon_obstacles.py; do pkill -9 -f "[${p:0:1}]${p:1}" 2>/dev/null; done
wait 2>/dev/null
