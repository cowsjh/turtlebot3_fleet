# ROS environment of this robot: source ros_ws/env.sh  (start.sh and stop.sh source it too)
#
# Set the robot's name once per Pi, in ~/.bashrc:  export WAFFLE_NAME=waffle1
# The name decides the ROS domain (waffle1-4: 63-66, table in turtlebot3_manipulation_bringup/waffle_identity.py).
# Without WAFFLE_NAME the shell's own ROS_DOMAIN_ID is used. A ROS_DOMAIN_ID that contradicts the name is an error.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -n "$WAFFLE_NAME" ]; then
  _domain=$(PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$WS/src/turtlebot3_manipulation_bringup" python3 -c \
    'import sys, waffle_identity as w; print(w.DOMAINS.get(sys.argv[1], ""))' "$WAFFLE_NAME")
  if [ -z "$_domain" ]; then
    echo "WAFFLE_NAME=$WAFFLE_NAME is unknown: use waffle1, waffle2, waffle3 or waffle4" >&2
    return 1
  fi
  if [ -n "$ROS_DOMAIN_ID" ] && [ "$ROS_DOMAIN_ID" != "$_domain" ]; then
    echo "$WAFFLE_NAME needs ROS_DOMAIN_ID=$_domain, but it is $ROS_DOMAIN_ID: remove it from ~/.bashrc" >&2
    return 1
  fi
  export ROS_DOMAIN_ID="$_domain"
fi
source "$WS/install/setup.bash"  # chains /opt/ros/lyrical itself: sourcing that first too only doubles the time
export FASTDDS_DEFAULT_PROFILES_FILE="$WS/fastdds.xml"
