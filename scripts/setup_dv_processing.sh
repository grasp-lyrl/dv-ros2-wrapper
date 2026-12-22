#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'EOF'
Usage: setup_dv_processing.sh [--source-only]
Prepare grasp-lyrl/dv-processing alongside dv-ros2-wrapper in
<workspace>/src, then build dv_ros2_capture and its dependencies with colcon.
Source ROS 2 first and keep the iniVation dv-processing 2.1.1 package installed.
Use --source-only to prepare the checkout without ROS or a build.
Fresh clones use master. Existing checkouts stay on their current revision.
Set DV_PROCESSING_REPO to override the default GitHub SSH clone URL.
Set DV_PROCESSING_REVISION to require a specific full Git commit ID.
EOF
}

fail() {
    echo "setup_dv_processing: $*" >&2
    exit 1
}

if (( $# > 1 )); then usage >&2; exit 2; fi
case "${1:-}" in
    -h|--help) usage; exit 0 ;;
    --source-only|'') ;;
    *) usage >&2; exit 2 ;;
esac

wrapper=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
src=$(dirname -- "$wrapper")
workspace=$(dirname -- "$src")
lib="$src/dv-processing"
repo=${DV_PROCESSING_REPO:-git@github.com:grasp-lyrl/dv-processing.git}
revision=${DV_PROCESSING_REVISION:-}

command -v git >/dev/null || fail "Install git first."
[[ -z "$revision" || "$revision" =~ ^[0-9a-f]{40}$ ]] ||
    fail "DV_PROCESSING_REVISION must be a full Git commit ID."
if [[ ${1:-} != --source-only ]]; then
    [[ ${src##*/} == src ]] || fail "Place the wrapper in <workspace>/src or use --source-only."
    [[ -n ${ROS_DISTRO:-} ]] || fail "Source /opt/ros/<distro>/setup.bash first or use --source-only."
    command -v colcon >/dev/null || fail "Install python3-colcon-common-extensions first."
fi

if [[ ! -e "$lib" && ! -L "$lib" ]]; then
    git clone --branch master --no-recurse-submodules -- "$repo" "$lib"
    # Keep master checked out when possible. Only switch a freshly cloned tree.
    if [[ -n "$revision" && $(git -C "$lib" rev-parse HEAD) != "$revision" ]]; then
        git -C "$lib" switch --detach "$revision"
    fi
fi
[[ -e "$lib/.git" ]] || fail "$lib already exists and is not a Git checkout."
camera="$lib/include/dv-processing/io/camera"
[[ -f "$lib/colcon.pkg" && -f "$camera/dvxplorer_m.hpp" && -f "$camera/camera_input_base.hpp" ]] ||
    fail "$lib is missing the dv-processing fork's camera headers or colcon.pkg."
head=$(git -C "$lib" rev-parse HEAD)
[[ -z "$revision" || "$head" == "$revision" ]] ||
    fail "Expected $revision but found $head in $lib. The existing checkout was left unchanged."
echo "Using dv-processing $head in $lib"
if [[ -n $(git -C "$lib" status --porcelain) ]]; then
    echo "Warning: local changes in $lib will be included in the build." >&2
fi
if ! grep -q 'IMU_TIMED_ON_RECEIPT = true' "$camera/dvxplorer_m.hpp"; then
    echo "Warning: this revision can stall Micro IMU delivery when events stop. Use the updated fork for independent IMU timing." >&2
elif ! grep -q 'setImmediateImuDelivery' "$camera/dvxplorer_m.hpp"; then
    echo "Warning: this revision batches Micro IMU reports. Update the fork to use lowLatencyImu." >&2
fi

if ! grep -q 'getBufferStatistics' "$camera/camera_input_base.hpp"; then
    echo "Warning: this revision cannot report live input queue overflows. Use the updated fork for diagnostics." >&2
fi

# The packaged Aeveon libraries replace the two private Glarus submodules.
modules=(cmake/modules tests/external/cli11 tests/external/boost-ut)
status=$(git -C "$lib" submodule status -- "${modules[@]}")
if grep -q '^[+U]' <<<"$status"; then
    fail "Unexpected submodule revision in $lib. Check git submodule status before proceeding."
fi
git -C "$lib" submodule update --init --jobs 3 -- "${modules[@]}"
if [[ ${1:-} == --source-only ]]; then exit 0; fi

cd "$workspace"
# Refresh find_package results even if an earlier build used /usr headers.
colcon build --base-paths "$lib" "$wrapper" --packages-up-to dv_ros2_capture \
    --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER=gcc-13 -DCMAKE_CXX_COMPILER=g++-13

for package in dv_ros2_messaging dv_ros2_capture; do
    dir=$(sed -n 's/^dv-processing_DIR:[^=]*=//p' "build/$package/CMakeCache.txt")
    [[ "$dir" == "$workspace/install/dv-processing/"* ]] ||
        fail "$package did not select the workspace dv-processing installation (found '$dir')."
    echo "$package uses $dir"
done
printf 'To use the driver, run: source %q\n' "$workspace/install/setup.bash"
