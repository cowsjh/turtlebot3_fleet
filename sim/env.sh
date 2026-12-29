# ROS environment of one sim robot: source sim/env.sh waffle1
# Same workspace as the real robot, but the domain of sim/robots.yaml and this PC only.
_SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_domain=$(python3 -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1])).get(sys.argv[2], {}).get("domain", ""))' \
  "$_SIM/robots.yaml" "$1")
if [ -z "$_domain" ]; then
  echo "usage: source sim/env.sh <robot in sim/robots.yaml>" >&2
  return 1
fi
# A shell set up for a real robot must not leak into the sim
unset WAFFLE_NAME ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID="$_domain"
source "$_SIM/../ros_ws/env.sh" || return 1
unset FASTDDS_DEFAULT_PROFILES_FILE  # that profile is for robots over Wi-Fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
