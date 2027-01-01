#!/usr/bin/env bash
# Build only the pinned common ROS interfaces in a separate workspace.
# No real robot, MoveIt, web controller, camera or fake action server is started.
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
mode="${1:---check-only}"
if [[ "$mode" != --check-only && "$mode" != --build ]]; then
  echo "Usage: bash scripts/integration_preflight.sh [--check-only|--build]" >&2
  exit 2
fi
# Keep the original hardware workspace/overlay and all private configs untouched.
manifest="$root/repos/integration.repos"
readarray -t pin < <(python3 - "$manifest" <<'PY'
import re, sys, yaml
spec = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["repositories"]["cafe_interfaces"]
assert spec["type"] == "git"
assert spec["url"] == "https://github.com/cafeOS-robotics/cafe_interfaces.git"
assert re.fullmatch(r"[0-9a-f]{40}", spec["version"])
print(spec["url"]); print(spec["version"])
PY
)
if [[ ${#pin[@]} -ne 2 ]]; then
  echo "Cannot read pinned interface source" >&2
  exit 2
fi
url="${pin[0]}"; revision="${pin[1]}"
work="$root/.local/integration-preflight-${revision:0:12}"
source_dir="$work/src/cafe_interfaces"
module="$root/modules/manipulation/solbin_doosan"
mkdir -p "$work/src"
if [[ ! -e "$source_dir" ]]; then
  git clone --no-checkout "$url" "$source_dir"
  git -C "$source_dir" checkout --detach "$revision"
else
  [[ -d "$source_dir/.git" ]] || { echo "Existing source is not a Git checkout; refusing to overwrite." >&2; exit 2; }
fi
[[ "$(git -C "$source_dir" remote get-url origin)" == "$url" ]] || { echo "Unexpected source repository" >&2; exit 2; }
[[ "$(git -C "$source_dir" rev-parse HEAD)" == "$revision" ]] || { echo "Existing checkout has another revision; refusing to reset." >&2; exit 2; }
[[ -z "$(git -C "$source_dir" status --porcelain --untracked-files=no)" ]] || { echo "Tracked team files modified; refusing to proceed." >&2; exit 2; }

# All these checks are independent of robot hardware and ROS networking.
export PYTHONPYCACHEPREFIX="$work/pycache"
python3 -m compileall -q "$module/src" "$module/tests" "$source_dir/cafe_common"
python3 "$module/tests/bringup_mock.py"
python3 "$root/tests/integration_contract_smoke.py" "$source_dir"
if command -v node >/dev/null 2>&1; then
  node --check "$module/src/static/app.js"
else
  echo "SKIP: Node.js missing; JavaScript syntax check not run."
fi
if [[ "$mode" == --check-only ]]; then
  echo "Offline preflight passed. ROS 2 build and runtime tests NOT performed."
  exit 0
fi

# Refuse to use a sourced non-Jazzy or existing overlay as build input.
[[ "${ROS_DISTRO:-jazzy}" == jazzy ]] || { echo "Open a clean ROS 2 Jazzy shell." >&2; exit 2; }
if [[ -n "${AMENT_PREFIX_PATH:-}" && "${AMENT_PREFIX_PATH}" != /opt/ros/jazzy ]]; then
  echo "Open a fresh terminal without an existing ROS workspace sourced." >&2
  exit 2
fi
[[ -r /opt/ros/jazzy/setup.bash ]] || { echo "BLOCKED: ROS 2 Jazzy is not installed." >&2; exit 3; }
source /opt/ros/jazzy/setup.bash
command -v colcon >/dev/null || { echo "BLOCKED: colcon is not installed." >&2; exit 3; }
export ROS_DOMAIN_ID=79 ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS CYCLONEDDS_URI
# No apt, rosdep installation or real hardware connection is invoked here.
colcon --log-base "$work/log" build --base-paths "$work/src" \
  --build-base "$work/build" --install-base "$work/install" \
  --packages-select cafe_interfaces cafe_common --symlink-install
source "$work/install/setup.bash"
python3 -m pytest -q "$source_dir/cafe_common/test/test_messages.py"
echo "Interface build and message tests passed. Full ROS flow, robot controls and physical tests NOT performed."
echo "Separate install: $work/install"
