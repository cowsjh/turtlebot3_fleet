#!/usr/bin/env bash
# Isaac Sim with N robots, and Nav2 for each: sim/start.sh [N, default 3] [run.py args, e.g. --headless]
# Ctrl+C stops everything. ISAAC_SIM_PYTHON: python of Isaac Sim 6.2 (default ~/IsaacSim_venv/bin/python).
N=3
if [[ "${1:-}" =~ ^[0-9]+$ ]]; then N=$1; shift; fi
SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_SIM_PYTHON="${ISAAC_SIM_PYTHON:-$HOME/IsaacSim_venv/bin/python}"
mapfile -t robots < <(python3 -c 'import sys, yaml; print(*list(yaml.safe_load(open(sys.argv[1])))[:int(sys.argv[2])], sep="\n")' "$SIM/robots.yaml" "$N")
[ "$N" -ge 1 ] && [ "${#robots[@]}" = "$N" ] || { echo "sim/robots.yaml has no $N robots" >&2; exit 1; }
[ -x "$ISAAC_SIM_PYTHON" ] || { echo "no Isaac Sim python at $ISAAC_SIM_PYTHON: set ISAAC_SIM_PYTHON" >&2; exit 1; }
if pgrep -u "$(id -u)" -f "$SIM/run.py" > /dev/null; then echo "this sim already runs" >&2; exit 1; fi
source "$SIM/env.sh" "${robots[0]}" || exit 1

LOGS=$(mktemp -d "${TMPDIR:-/tmp}/turtlebot3_fleet_sim.XXXX")
pids=()
stop() {
  trap - EXIT INT TERM
  echo "stopping ..."
  [ ${#pids[@]} -gt 0 ] && kill -INT -- "${pids[@]/#/-}" 2> /dev/null
  for _ in $(seq 25); do kill -0 -- "${pids[@]/#/-}" 2> /dev/null || return; sleep 0.2; done
  kill -KILL -- "${pids[@]/#/-}" 2> /dev/null
}
trap stop EXIT
trap 'exit 130' INT TERM
set -m  # one process group per child, so stop reaches the nodes a launch started

"$ISAAC_SIM_PYTHON" "$SIM/run.py" --robots "$N" "$@" > "$LOGS/isaac.log" 2>&1 &
pids+=($!)
echo "logs: $LOGS"
echo "Isaac Sim is starting ..."
until grep -q "SIM READY" "$LOGS/isaac.log"; do
  kill -0 "${pids[0]}" 2> /dev/null || { echo "Isaac Sim exited, see $LOGS/isaac.log" >&2; exit 1; }
  sleep 1
done
for robot in "${robots[@]}"; do
  (source "$SIM/env.sh" "$robot" && exec ros2 launch "$SIM/robot.launch.py" "robot:=$robot") > "$LOGS/$robot.log" 2>&1 &
  pids+=($!)
  echo "$robot: Nav2 is starting"
done
wait -n  # one died or the Isaac window was closed: stop the rest
echo "a process ended, see $LOGS"
