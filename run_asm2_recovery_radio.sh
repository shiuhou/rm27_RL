#!/usr/bin/env bash
# Simulator-only GUI + USB input. No network, serial ports or flight hardware output.
set -euo pipefail
project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ " ${*} " == *" --headless-smoke "* ]]; then
  exec bash "$project_dir/run_asm2_local_recovery.sh" -m rm27_asm2.recovery_teleop "$@"
fi
: "${DISPLAY:?Run from the graphical desktop with DISPLAY set (X11 or XWayland).}"
[[ -d /tmp/.X11-unix ]] || { echo 'X11 socket not found.' >&2; exit 1; }
output_relative=.agents/runs/recovery-local-20261130
mkdir -p "$project_dir/$output_relative/tmp"
extra=()
if [[ -d /run/udev ]]; then
  extra+=(--mount type=bind,src=/run/udev,dst=/run/udev,readonly)
fi
# Read-only input device access; no --privileged and no other hardware devices.
for device in /dev/input/event* /dev/input/js*; do
  [[ -e "$device" ]] || continue
  extra+=(--device "$device:$device:r")
done
for group_id in $(id -G); do extra+=(--group-add "$group_id"); done
if [[ -n "${XAUTHORITY:-}" && -f "$XAUTHORITY" ]]; then
  extra+=(--mount "type=bind,src=$XAUTHORITY,dst=/tmp/radio-xauthority,readonly" --env XAUTHORITY=/tmp/radio-xauthority)
elif [[ -f "$HOME/.Xauthority" ]]; then
  extra+=(--mount "type=bind,src=$HOME/.Xauthority,dst=/tmp/radio-xauthority,readonly" --env XAUTHORITY=/tmp/radio-xauthority)
fi
python_entry='set -e
export CARB_APP_PATH=/isaac-sim/kit ISAAC_PATH=/isaac-sim EXP_PATH=/isaac-sim/apps
source /isaac-sim/setup_python_env.sh
export RESOURCE_NAME=IsaacSim LD_PRELOAD=/isaac-sim/kit/libcarb.so
exec /isaac-sim/kit/python/bin/python3 -m rm27_asm2.recovery_teleop "$@"'
exec docker run --rm --init --network none --cpus 2 \
 --user "$(id -u):$(id -g)" --ulimit core=0 \
 --env DISPLAY --env LIBGL_ALWAYS_SOFTWARE=1 --env SDL_AUDIODRIVER=dummy \
 --env SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS=1 \
 --env PYTHONDONTWRITEBYTECODE=1 --env PYTHONUNBUFFERED=1 \
 --env OMP_NUM_THREADS=1 --env OPENBLAS_NUM_THREADS=1 \
 --env "TMPDIR=/workspace/$output_relative/tmp" \
 --env 'PYTHONPATH=/workspace/vendor/python:/workspace/src:/workspace' \
 --mount 'type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly' \
 --mount "type=bind,src=$project_dir,dst=/workspace,readonly" \
 --mount "type=bind,src=$project_dir/$output_relative,dst=/workspace/$output_relative" \
 "${extra[@]}" --workdir /workspace --entrypoint /bin/bash \
 sha256:9c5b00fb775c65913f78f22eadb56912853c1f9f1c38828e53fb99369e29c49e \
 -c "$python_entry" rm27-radio "$@"
