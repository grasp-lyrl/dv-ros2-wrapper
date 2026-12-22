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

The first run clones the `master` branch of `grasp-lyrl/dv-processing` into
`src/dv-processing` with full history. For HTTPS, set
`DV_PROCESSING_REPO=https://github.com/grasp-lyrl/dv-processing.git` before
the first run. If the checkout already exists, the script uses its current
revision and local edits. It prints the commit ID and never pulls or switches
an existing checkout.

The script initializes only the three public submodules. The fork's `colcon.pkg`
selects the packaged Aeveon libraries, so you do not need credentials for the
private Glarus repositories.

It builds `dv_ros2_capture` and its dependencies in Release mode, clears stale
CMake cache entries and checks that both messaging and capture selected
`install/dv-processing`. CUDA is unnecessary for this build. To verify manually, run

```bash
grep '^dv-processing_DIR:' build/dv_ros2_{messaging,capture}/CMakeCache.txt
```

For a reproducible build, start with a clean checkout and save its full commit
ID. Set `DV_PROCESSING_REVISION` to that ID when building in another workspace.
The script checks out the requested commit on a fresh clone and stops if an
existing checkout points elsewhere.

```bash
revision="$(git -C src/dv-processing rev-parse HEAD)"
DV_PROCESSING_REVISION="$revision" ./src/dv-ros2-wrapper/scripts/setup_dv_processing.sh
```

Rebuild the driver after updating the fork. Its camera code is header-only.
Older versions, including `2e7cec0b`, lack independent Micro IMU timing,
immediate delivery or queue counters. The script warns about missing features.
At startup, look for `DVXplorerM IMU uses USB report times mapped to the camera clock`
and check that the IMU sample count keeps increasing in a quiet scene.
See [Micro IMU timing](dv_ros2_capture/README.md#dvxplorer-micro-imu) and
[live diagnostics](dv_ros2_capture/README.md#checking-live-input-queues).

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

## Running two live cameras

After building and sourcing the workspace, start both cameras with one command.

```bash
ros2 launch dv_ros2_capture dual_camera.launch.py
```

The launch binds USB serial `DXUS0031` to `/cam0` and `DXUS0034` to `/cam1`.
Each namespace has its own `events`, `imu` and `camera_info` topics. The two
capture nodes share a process by default. Add `separate_processes:=true`
for independent restarts. See the [dual-camera guide](dv_ros2_capture/README.md#two-live-cameras)
for serial overrides, calibration, recording and clock limitations.

For high event rates, add `bag:=/path/to/new_bag` to record uncompressed
MCAP. Check `/cam0/diagnostics` and `/cam1/diagnostics` for input queue
overwrites. These counters require the updated local dv-processing headers.

## Event stream and compatibility

The capture node publishes **one** event topic, `events`, of type
`dv_ros2_msgs/msg/PackedEvents`. This changes the type on the existing topic.
Rebuild the workspace and migrate external subscribers before recording.
The [capture guide](dv_ros2_capture/README.md#subscribing-to-events) includes
C++ examples, [compressed MCAP recording](dv_ros2_capture/README.md#recording-and-checking-timestamps),
bag conversion, and IMU timing checks.

## Repository structure

The `dv-ros2-wrapper` directory inside this repository contains the following packages:

- `dv_ros2_msgs` - Basic message types for iniVation cameras (events, frames, IMU, triggers)
- `dv_ros2_messaging` - C++ headers for using dv-processing within ROS2 nodes
- `dv_ros2_capture` - Camera driver node supporting live streaming from iniVation cameras
- `dv_ros2_visualization` - Simple event stream visualization node
