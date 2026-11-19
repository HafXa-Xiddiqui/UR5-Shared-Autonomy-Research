#!/usr/bin/env bash
# Simulation ONLY: starts UR5 MoveIt + Servo + RViz from Terminal 2.
# Requires Terminal 1 (mock UR5 driver) to remain running.
# No physical robot motion is requested by this launcher.
set -eo pipefail

# VS Code launched from Snap can inject a core20 glibc into ROS/Qt executables.
# Remove those paths BEFORE sourcing ROS; preserve other library paths (including Ogre).
clean_colon_path() {
  local name="$1" value="${!1:-}" part output=""
  local -a parts=()
  IFS=':' read -r -a parts <<< "$value"
  for part in "${parts[@]}"; do
    case "$part" in
      ''|/snap/*|/var/lib/snapd/*) ;;
      *) output+="${output:+:}${part}" ;;
    esac
  done
  export "$name=$output"
}
clean_colon_path LD_LIBRARY_PATH
unset LD_PRELOAD LD_AUDIT
for name in QT_PLUGIN_PATH QT_QPA_PLATFORM_PLUGIN_PATH GTK_PATH GIO_EXTRA_MODULES LIBGL_DRIVERS_PATH; do
  if [[ "${!name:-}" == *'/snap/'* || "${!name:-}" == *'/var/lib/snapd/'* ]]; then
    unset "$name"
  fi
done

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo 'ERROR: ROS 2 Jazzy not found at /opt/ros/jazzy.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=47
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Some Ubuntu Ogre packages install libOgreMain outside standard linker paths.
for ogre in /usr/lib/x86_64-linux-gnu/OGRE-1.12 /usr/lib/x86_64-linux-gnu/OGRE-1.12.10; do
  if [[ -d "$ogre" ]]; then
    export LD_LIBRARY_PATH="$ogre${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  fi
done

printf 'Simulation only | ROS_DOMAIN_ID=%s | DISPLAY=%s\n' "$ROS_DOMAIN_ID" "${DISPLAY:-<unset>}"
echo 'Checking mock driver robot_description publisher...'
info="$(ros2 topic info /robot_description 2>/dev/null || true)"
if ! grep -Eq 'Publisher count: [1-9][0-9]*' <<< "$info"; then
  echo 'ERROR: No /robot_description publisher. Start Terminal 1: bash scripts/01_mock_driver.sh' >&2
  exit 2
fi

echo 'Starting MoveIt + Servo (RViz will start explicitly from this same terminal)...'
ros2 launch ur_moveit_config ur_moveit.launch.py \
  ur_type:=ur5 launch_rviz:=false launch_servo:=true &
moveit_pid=$!
cleanup() {
  trap - EXIT INT TERM
  if kill -0 "$moveit_pid" 2>/dev/null; then
    kill -INT "$moveit_pid" 2>/dev/null || true
  fi
  wait "$moveit_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Let robot_description and MoveIt start. The exact readiness check remains
# visible in the terminal if another launch problem occurs.
sleep 5
if ! kill -0 "$moveit_pid" 2>/dev/null; then
  echo 'ERROR: MoveIt launch exited early; inspect the messages above.' >&2
  exit 3
fi

rviz_config=""
moveit_share="$(ros2 pkg prefix ur_moveit_config 2>/dev/null || true)/share/ur_moveit_config"
for candidate in "$moveit_share/config/moveit.rviz" "$moveit_share/config/ur_moveit.rviz" "$moveit_share/config/ur5.rviz"; do
  if [[ -f "$candidate" ]]; then
    rviz_config="$candidate"
    break
  fi
done
if [[ -z "$rviz_config" && -d "$moveit_share" ]]; then
  rviz_config="$(find "$moveit_share" -name '*.rviz' -type f -print -quit 2>/dev/null || true)"
fi

echo 'Starting RViz directly in Terminal 2...'
if [[ -n "$rviz_config" ]]; then
  echo "RViz config: $rviz_config"
  ros2 run rviz2 rviz2 -d "$rviz_config"
else
  echo 'No packaged RViz config found; starting default RViz.'
  ros2 run rviz2 rviz2
fi
