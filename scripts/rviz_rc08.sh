#!/bin/bash
# View the robot in RViz on THIS PC.   scripts/rviz_rc08.sh            (robot at 10.64.80.108, ROS domain 108)
#   ROBOT_IP=10.64.80.108 DOMAIN=108 ROBOT=rc08 scripts/rviz_rc08.sh
# The PC and rc08 are on different subnets, so DDS multicast discovery does not cross: this builds a unicast
# discovery profile towards the robot (it lists 40 participant ports: every ROS process on rc08 is one participant).
ROBOT_IP=${ROBOT_IP:-10.64.80.108}; DOMAIN=${DOMAIN:-108}; export ROBOT=${ROBOT:-rc08}
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash
MYIP=$(ip route get "$ROBOT_IP" | sed -n 's/.* src \([0-9.]*\).*/\1/p')
[ -n "$MYIP" ] || { echo "no route to $ROBOT_IP"; exit 1; }
XML=/tmp/fastdds_${ROBOT}_unicast.xml
{
  echo '<?xml version="1.0" encoding="UTF-8" ?><profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
  echo "<transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type><interfaceWhiteList><address>$MYIP</address></interfaceWhiteList></transport_descriptor></transport_descriptors>"
  echo '<participant profile_name="unicast" is_default_profile="true"><rtps><userTransports><transport_id>udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports><builtin><initialPeersList>'
  for i in $(seq 0 39); do echo "<locator><udpv4><address>$ROBOT_IP</address><port>$((7400 + 250 * DOMAIN + 10 + 2 * i))</port></udpv4></locator>"; done
  echo '</initialPeersList></builtin></rtps></participant></profiles>'
} > "$XML"
export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$XML
ros2 daemon stop >/dev/null 2>&1
python3 "$HERE/trace_path.py" & TRACE=$!                  # /executed_path from the Vicon poses
trap 'kill $TRACE 2>/dev/null' EXIT
rviz2 -d "$HERE/../config/nav.rviz"
