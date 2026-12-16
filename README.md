# DV ROS2

ROS2 drivers and sample nodes for iniVation cameras and DV software infrastructure.

## Installation on Ubuntu

The optimized camera driver uses [grasp-lyrl/dv-processing](https://github.com/grasp-lyrl/dv-processing).
The [setup script](scripts/setup_dv_processing.sh) clones the fork and builds the
driver. The example uses Ubuntu 24.04 with ROS 2 Jazzy installed and GitHub SSH
access to both repositories. Adjust the ROS setup path for your distribution.

Keep iniVation's **dv-processing 2.1.1** package installed. It supplies the Aeveon
libraries and build dependencies. The script installs the custom headers into
the workspace and leaves the system installation intact.

```bash
source /opt/ros/jazzy/setup.bash
sudo add-apt-repository ppa:ubuntu-toolchain-r/test
sudo add-apt-repository ppa:inivation-ppa/inivation
sudo apt update
sudo apt install git gcc-13 g++-13 'dv-processing=2.1.1-*' \
    python3-rosdep python3-colcon-common-extensions python3-colcon-metadata
```

If this is the first use of `rosdep` on the machine, run `sudo rosdep init` once.
For a new workspace, clone the wrapper and install its ROS dependencies.
Skip the clone if the wrapper is already in your workspace's `src` directory.

```bash
mkdir -p ~/dv_ws/src
cd ~/dv_ws
git clone git@github.com:grasp-lyrl/dv-ros2-wrapper.git src/dv-ros2-wrapper
rosdep update
rosdep install --from-paths src/dv-ros2-wrapper --ignore-src -r -y
```

## Building with the local dv-processing checkout

From the workspace root in a shell with ROS 2 sourced, run

```bash
./src/dv-ros2-wrapper/scripts/setup_dv_processing.sh
source install/setup.bash
```

The script clones `git@github.com:grasp-lyrl/dv-processing.git` into
`src/dv-processing` with full history. It uses [commit 2e7cec0b](https://github.com/grasp-lyrl/dv-processing/commit/2e7cec0b27ebb1a07243bda251b19dc35a18c152),
which includes the camera readout optimizations on top of iniVation 2.1.1.
For HTTPS, set `DV_PROCESSING_REPO=https://github.com/grasp-lyrl/dv-processing.git`
in your environment before the first run.

The script initializes only the three public submodules. The fork's `colcon.pkg`
selects the packaged Aeveon libraries, so you do not need credentials for the
private Glarus repositories.

It builds `dv_ros2_capture` and its dependencies in Release mode, clears stale
CMake cache entries and checks that both messaging and capture selected
`install/dv-processing`. CUDA is unnecessary for this build. To verify manually, run

```bash
grep '^dv-processing_DIR:' build/dv_ros2_{messaging,capture}/CMakeCache.txt
```

The script reuses an existing checkout at the pinned commit and warns about
local edits. If you have the previous patch-based checkout or another revision,
it stops without switching branches. Preserve that checkout and use a fresh
workspace for the fork. The camera code is header-only, so rebuild the capture
component after editing it.

### Preparing sources for a custom build

Use `--source-only` to prepare the fork and its submodules without running colcon.
This also works on a host without ROS when the build runs inside a container.

```bash
./src/dv-ros2-wrapper/scripts/setup_dv_processing.sh --source-only
colcon build --packages-up-to dv_ros2_capture --cmake-clean-cache \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_C_COMPILER=gcc-13 -DCMAKE_CXX_COMPILER=g++-13
```

For a stock comparison, use a fresh ROS shell and separate build and install
directories. Omit the source preparation step and add
`--packages-ignore dv-processing` before `--cmake-args` if the sibling exists.
See the [readout measurements](scripts/profile/REPORT.md#dv-processing-camera-readout)
and [benchmark instructions](scripts/profile/README.md#dv-processing-camera-readout).

### Optional full workspace build

To include visualization and monodepth, install the additional dependencies
and adjust the CUDA path for your machine. Monodepth also requires PyTorch
or LibTorch. Run the source preparation step above first to include the
optimized camera code.

```bash
sudo apt install dv-runtime-dev ros-dev-tools "ros-${ROS_DISTRO}-camera-info-manager" "ros-${ROS_DISTRO}-tf2-sensor-msgs"
colcon build --symlink-install --parallel-workers 4 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
                 -DCMAKE_C_COMPILER=gcc-13 \
                 -DCMAKE_CXX_COMPILER=g++-13 \
                 -DCUDAToolkit_ROOT=/usr/local/cuda-12.8
```

## Verifying the build

Connect the camera and run the capture-only launch file from the workspace root.

```bash
source install/setup.bash
ros2 launch dv_ros2_capture capture.launch.py
```

In a second sourced shell, check `ros2 topic hz /events` and `ros2 topic hz /imu`.
The alternative `ros2 launch dv_ros2_capture driver.launch.py` also requires the
external `rosbag2_composable_recorder` package.

Without a camera, replay the sample recording included in the checkout.
The capture node exits at the end of the recording.

```bash
source install/setup.bash
config="$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config"
ros2 run dv_ros2_capture capture_node --ros-args \
    --params-file "$config/settings.yaml" --params-file "$config/dynamic.yaml" \
    -p aedat4FilePath:="$PWD/src/dv-processing/tests/io/test_files/sample_data.aedat4"
```

## Event stream and compatibility

The capture node publishes **one** event topic, `events`, of type
`dv_ros2_msgs/msg/PackedEvents`. This changes the type on the existing topic.
Rebuild the workspace and migrate external subscribers before recording.
The [capture guide](dv_ros2_capture/README.md#subscribing-to-events) includes
C++ examples, bag conversion, and IMU timing checks.

## Repository structure

The `dv-ros2-wrapper` directory inside this repository contains the following packages:

- `dv_ros2_msgs` - Basic message types for iniVation cameras (events, frames, IMU, triggers)
- `dv_ros2_messaging` - C++ headers for using dv-processing within ROS2 nodes
- `dv_ros2_capture` - Camera driver node supporting live streaming from iniVation cameras
- `dv_ros2_visualization` - Simple event stream visualization node
