#!/usr/bin/env bash
# Robot bringup + Nav2 with the team's Fast DDS profile: ros_ws/start.sh [robot.launch.py args]
#   ros_ws/start.sh                 robot without the arm, then Nav2 with maps/arena_1216_final.yaml
#   ros_ws/start.sh arm:=true       robot with the arm
#   ros_ws/start.sh map:=<yaml>     another map
#   ros_ws/start.sh map:=none       bringup only, no Nav2
#
# env.sh sets the environment: ROS domain from WAFFLE_NAME, this ros_ws, and ros_ws/fastdds.xml (peer range 64: a peer's
# 5th and later processes are found too). ros_ws/stop.sh stops it.
source "$(dirname "${BASH_SOURCE[0]}")/env.sh" || exit 1

# The CLI daemon keeps the settings it started with: restart it so ros2 topic/node list use this profile. In the
# background: the launch does not need the daemon, and the two CLI calls take seconds on the Pi.
{ ros2 daemon stop; ros2 daemon start; } > /dev/null 2>&1 &

echo "turtlebot3_fleet: ${WAFFLE_NAME:-no WAFFLE_NAME} · domain ${ROS_DOMAIN_ID:-0} · Fast DDS profile $FASTDDS_DEFAULT_PROFILES_FILE"
case " $* " in *" map:="*) ;; *) set -- "map:=$WS/../maps/arena_1216_final.yaml" "$@" ;; esac
exec ros2 launch turtlebot3_manipulation_bringup robot.launch.py "$@"
