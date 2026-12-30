#!/usr/bin/env bash
# Fleet dashboard on the PC: dashboard/start.sh sim | dashboard/start.sh real waffle1=<IP> waffle2=<IP> ...
source /opt/ros/lyrical/setup.bash
exec python3 "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/dashboard.py" "$@"
