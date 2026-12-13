#!/bin/bash
# Run ON the robot (rc08):  lab.sh start | stop | status
# Control stack (robochief_ros2_control: drive, EKF, Vicon map->odom; no wp_follower) + this Nav2 stack (lab.launch.py).
#   MAX_VEL=0.5 MAX_ACC=1.0 BAG=1 lab.sh start      (LAB_ARGS="fleet:=true max_offset:=0.25": FMS robot)
# Same ROS env as the web UI (domain 108, no-SHM DDS profile). start ENERGIZES THE DRIVE (it holds still until a goal).
# Don't run it next to ~/nav_stack.sh (the Python stack): stop that first.
. /run/rc-webui-ros.sh 2>/dev/null
WS=${NAV2_WS:-$HOME/nav2_ws}
. "$WS/install/setup.bash"
export ROBOT=${ROBOT:-rc08}
LOG=/tmp/nav2_lab; mkdir -p "$LOG" ~/bags
launch() { local n=$1; shift; setsid nohup ros2 launch "$@" > "$LOG/$n.log" 2>&1 & }
# pkill -f would also match the shell that typed this command line (an ssh one-liner): skip our own parents
killpat() { local p; for p in $(pgrep -f "$1"); do [ "$p" = "$$" ] || [ "$p" = "$PPID" ] || kill -"$2" "$p" 2>/dev/null; done; }
PATS='ros2_control_node|robot_state_publisher|joy_node|teleop_node|ekf_node|vicon_map_odom|safety.py|crazyflie_imu_bridge|sub_mqtt|vicon_obstacles.py|coverage_server|planner_server|controller_server|behavior_server|bt_navigator|waypoint_follower|lifecycle_manager|bt_viewer.py|ros2 bag record'

case "$1" in
  start)
    for p in $(pgrep -f "ros2_control_node|wp_follower.py|controller_server"); do
      [ "$p" = "$$" ] || [ "$p" = "$PPID" ] || { echo "a stack is already running: $0 stop (or ~/nav_stack.sh stop)"; exit 1; }; done
    launch bringup robochief_ros2_control bringup.launch.py use_crazyflie_imu:=true use_rviz:=false vesc_transport:=serial \
      use_vicon:=true vicon_pose_topic:=/$ROBOT/vicon_pose use_wp_follower:=false
    launch nav2 robochief_nav2_bringup lab.launch.py max_vel:=${MAX_VEL:-0.5} max_acc:=${MAX_ACC:-1.0} $LAB_ARGS
    [ -n "$BAG" ] && setsid nohup ros2 bag record -a -x "(.*image.*|.*compressed.*|.*costmap.*)" \
      -o ~/bags/nav2_$(date +%Y%m%d_%H%M%S) > "$LOG/bag.log" 2>&1 &
    echo "starting; ~20 s until ready. logs: $LOG/*.log   check: $0 status" ;;
  stop)
    killpat "ros2 launch (robochief_ros2_control|robochief_nav2_bringup)" TERM; sleep 4
    killpat "$PATS" TERM; sleep 3      # ros2 launch leaves children behind: take them down by name
    killpat "$PATS" KILL; echo stopped ;;
  status)
    ps -eo pid,etime,args | grep -E "$PATS" | grep -v grep | cut -c1-110
    echo "--- lifecycle:"; for n in planner_server controller_server behavior_server bt_navigator; do
      printf "%-18s %s\n" $n "$(timeout 5 ros2 lifecycle get /$n 2>/dev/null)"; done ;;
  *) echo "usage: $0 start|stop|status"; exit 1 ;;
esac
