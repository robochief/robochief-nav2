#!/bin/bash
# RViz on THIS PC for lab.launch.py on the robot:  lab_rviz.sh   (ROBOT_IP=10.64.80.108 DOMAIN=108)
# FMS_MAP=~/Works/robochief-fms/maps/lab_st.yaml also serves that FMS map as /map (map.launch.py, from here) for display.
# The PC and rc08 are on different subnets, so DDS multicast discovery does not cross: unicast discovery profile
# towards the robot (40 participant ports: every ROS process there is one) and this PC's own participants (16).
ROBOT_IP=${ROBOT_IP:-10.64.80.108}; DOMAIN=${DOMAIN:-108}
source /opt/ros/humble/setup.bash
MYIP=$(ip route get "$ROBOT_IP" | sed -n 's/.* src \([0-9.]*\).*/\1/p')
[ -n "$MYIP" ] || { echo "no route to $ROBOT_IP"; exit 1; }
XML=/tmp/fastdds_lab_unicast.xml
{
  echo '<?xml version="1.0" encoding="UTF-8" ?><profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
  echo "<transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type><interfaceWhiteList><address>$MYIP</address></interfaceWhiteList></transport_descriptor></transport_descriptors>"
  echo '<participant profile_name="unicast" is_default_profile="true"><rtps><userTransports><transport_id>udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports><builtin><initialPeersList>'
  for i in $(seq 0 39); do echo "<locator><udpv4><address>$ROBOT_IP</address><port>$((7400 + 250 * DOMAIN + 10 + 2 * i))</port></udpv4></locator>"; done
  for i in $(seq 0 15); do echo "<locator><udpv4><address>$MYIP</address><port>$((7400 + 250 * DOMAIN + 10 + 2 * i))</port></udpv4></locator>"; done
  echo '</initialPeersList></builtin></rtps></participant></profiles>'
} > "$XML"
export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$XML
ros2 daemon stop >/dev/null 2>&1
if [ -n "$FMS_MAP" ]; then
  source "$(cd "$(dirname "$0")" && pwd)/../../../install/setup.bash" 2>/dev/null || source "$(ros2 pkg prefix robochief_nav2_bringup)/share/robochief_nav2_bringup/local_setup.bash"
  ros2 launch robochief_nav2_bringup map.launch.py map:="$FMS_MAP" > /tmp/lab_fms_map.log 2>&1 & MAP=$!
  trap 'kill $MAP 2>/dev/null' EXIT
fi
echo "export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$XML  # for ros2 CLI here"
rviz2 -d "$(cd "$(dirname "$0")" && pwd)/../config/lab.rviz" "$@"
