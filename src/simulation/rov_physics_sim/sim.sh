#!/bin/bash
# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Run the ROV physics sim in Docker without opening the dev container: Linux, or WSL on Windows.
#
#   src/simulation/rov_physics_sim/sim.sh up      build if needed, start the sim (Foxglove: ws://localhost:8766)
#   src/simulation/rov_physics_sim/sim.sh fly     fly it from the keyboard (w/a/s/d, r/f, q/e, ... x to quit)
#   src/simulation/rov_physics_sim/sim.sh demo    a scripted tour, hands off
#   src/simulation/rov_physics_sim/sim.sh test    build and run every package's unit tests
#   src/simulation/rov_physics_sim/sim.sh logs    follow the sim's output
#   src/simulation/rov_physics_sim/sim.sh down    stop it
#
# Extra launch arguments go after `up`, e.g. `sim.sh up props:=false station:=wall_left`.
# Builds live in a Docker volume (rov_sim_build), so they don't touch the repo's build/ folders.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
IMAGE="rov-sim:latest"
NAME="rov-sim"
VOLUME="rov_sim_build"
# Only the ones in this checkout: rov_thrust_allocator, rov_hold, rov_comms_loss and rov_autonomy
# aren't on main yet, and colcon stops on a package it can't find.
PACKAGES=""
for p in wato_test rov_thrust_allocator thrust_allocator thruster_driver rov_hold rov_comms_loss rov_autonomy rov_physics_sim; do
  if grep -rqs --include=package.xml "<name>$p</name>" "$REPO/src"; then PACKAGES="$PACKAGES $p"; fi
done
B="--build-base /ws/build --install-base /ws/install"
SETUP="source /opt/ros/jazzy/setup.bash"

image() {
  # Rebuild when the dev container's Dockerfile changed (Docker's cache makes this quick otherwise)
  docker build -q -t "$IMAGE" "$REPO/.devcontainer" >/dev/null
}

run() {  # a one-off container with the repo and the build volume
  docker run --rm -v "$REPO":/workspace -v "$VOLUME":/ws -w /workspace "$IMAGE" bash -c "$1"
}

build_cmd="$SETUP && colcon --log-base /ws/log build $B --packages-up-to $PACKAGES --event-handlers console_direct- 2>&1 | grep -E '^(Summary|Failed|---|  )' || true"

case "${1:-}" in
  up)
    shift
    image
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    echo "Building..."
    run "$build_cmd"
    docker run -d --name "$NAME" -p 8766:8766 -v "$REPO":/workspace -v "$VOLUME":/ws -w /workspace "$IMAGE" \
      bash -c "$SETUP && source /ws/install/setup.bash && ros2 launch rov_physics_sim sim.launch.py headless:=true spawn_z:=-1.0 $*" >/dev/null
    for _ in $(seq 1 60); do
      # (grep without -q: -q stops reading early, and pipefail would count that as a failure)
      if docker logs "$NAME" 2>&1 | grep "Server listening on port 8766" >/dev/null; then
        echo "Sim running. Foxglove: open ws://localhost:8766 (layout: src/simulation/rov_physics_sim/foxglove/rov_sim.json)"
        exit 0
      fi
      sleep 2
    done
    echo "The sim didn't come up. Its last output:" >&2
    docker logs "$NAME" 2>&1 | tail -30 >&2
    exit 1
    ;;
  fly)
    docker exec -it "$NAME" bash -c "$SETUP && source /ws/install/setup.bash && ros2 run rov_physics_sim wrench_teleop"
    ;;
  demo)
    docker exec -it "$NAME" bash -c "$SETUP && source /ws/install/setup.bash && ros2 run rov_physics_sim wrench_teleop --demo"
    ;;
  test)
    image
    run "$build_cmd && source /ws/install/setup.bash && colcon --log-base /ws/log test $B --packages-select $PACKAGES --event-handlers console_direct- >/dev/null 2>&1; colcon test-result --test-result-base /ws/build --verbose | tail -25"
    ;;
  logs)
    docker logs -f "$NAME"
    ;;
  down)
    docker rm -f "$NAME" >/dev/null 2>&1 && echo "Sim stopped." || echo "The sim wasn't running."
    ;;
  *)
    sed -n '16,25p' "$0" | sed 's/^# \{0,1\}//'
    exit 1
    ;;
esac
