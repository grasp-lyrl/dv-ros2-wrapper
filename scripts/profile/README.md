# Profiling the DV ROS 2 driver

See [the Orin NX measurements](REPORT.md) for results, tradeoffs and recommended next tests.
These optional tools do not change the driver or get built by colcon. Use a sourced
ROS 2 workspace with the current driver installed, a Linux host with per-thread
`/proc/.../schedstat`, NumPy and PyYAML. The MCAP tests also need rosbag2 and its
MCAP storage plugin. Stop any other camera driver and use an unused ROS domain so
other subscribers do not change the workload.

The original [profile](REPORT.md) used the dv-processing 2.1.1 MIPI timeout
of 2,000 µs. The driver now defaults to 250 µs. To reproduce the original live
tests on a Micro, append `--mipi-timeout-us 2000` to the live commands.

From this directory, build the tools outside the source tree.

```bash
export ROS_DOMAIN_ID=72
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
out=$(mktemp -d)
cmake -S . -B "$out/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG"
cmake --build "$out/build" -j2
"$out/build/codec" > "$out/codec.csv"
```

## High-rate transport and recording

See [driver-only measurements up to 100 million events/s per camera](REPORT.md#driver-throughput-up-to-100-million-events-per-second-per-camera).
For separate processes using Fast DDS on the same host, compare the default
with [this optional 16 MiB shared-memory profile](../../dv_ros2_capture/config/fastdds_shm_16m.xml).
Set it in each test shell before starting the nodes and recorder. Use an
isolated ROS domain. The profile configures both UDPv4 and shared memory
and replaces the participant's built-in transport configuration. Check
available space in `/dev/shm` for all participants. Use a new shell to
return to your usual DDS settings.

```bash
# From dv-ros2-wrapper after sourcing the ROS workspace
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=89
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_DEFAULT_PROFILES_FILE="$PWD/dv_ros2_capture/config/fastdds_shm_16m.xml"
export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
```

Launch the cameras without the `bag` argument. To test a 512 MiB recorder
cache separately, use the command below in a second configured shell. Select
a new output directory. The profile runs recorded only events and IMU. This
example also saves the per-camera queue diagnostics for live checks.

```bash
ros2 bag record -s mcap --output pair_high_rate --max-cache-size 536870912 \
  --qos-profile-overrides-path dv_ros2_capture/config/recorder_qos.yaml --topics \
  /cam0/events /cam0/imu /cam0/diagnostics /cam1/events /cam1/imu /cam1/diagnostics
```

At 100 million events/s combined, budget over 24 GB per minute. Check
both the transport loss reports and the recorder's final cache loss
summary after Ctrl+C. The camera queue counters can remain at zero
overwrites when the recorder loses messages.

## Live tests

For a high-rate pair, use the [dual capture launch](../../dv_ros2_capture/README.md#subscribe-and-record-the-pair)
with `bag:=/absolute/path/to/new_bag`. Record the per-camera
`diagnostics` topics in addition to the sensor streams. Inspect the
overwritten sample totals, recorder transport loss report and distribution
of receipt offsets separately. See [the two-camera results](REPORT.md#two-live-cameras).
The single-camera command below uses a different workload.

The runner opens the camera for each case and uses the installed capture
`settings.yaml`. It overrides `timeIncrement` in microseconds. Keep the scene
and illumination consistent. The defaults assume the camera has IMU and events
enabled. `estimate` requires a DVXplorer Micro. Recording creates **real bags**
in the output folder. Check free space and choose a location appropriate for
the data. Each command requires a fresh output directory.

```bash
python3 run.py "$out/base" --probe "$out/build/probe" --periods 1000 \
    --modes intra dds idle standalone events imu estimate record zstd --seconds 4 --repeats 2
python3 run.py "$out/sweep" --probe "$out/build/probe" --periods 2000 4000 8000 \
    --modes intra dds record --seconds 4 --repeats 2
python3 run.py "$out/drift" --probe "$out/build/probe" --periods 1000 \
    --modes dds --seconds 60 --repeats 1
python3 run.py "$out/qos" --probe "$out/build/probe" --periods 1000 4000 \
    --modes zstd --seconds 5 --repeats 2 \
    --qos "$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config/recorder_qos.yaml"
python3 compare_mcap.py "$out/base/01-record-1000/bag" --repeats 7 --check-sensors
```

For the [live driver review](REPORT.md#live-driver-review), run the same
command from each sourced build in alternating order. Use a unique output
directory for each trial. Add `--queue-notifications` for the optional live
mode with the updated fork. The runner checks the driver log to verify the
mode. Compare CPU and both p95 and p99 callback gaps across trials.

```bash
python3 run.py "$out/timed" --probe "$out/build/probe" --periods 1000 \
    --modes intra standalone dds --seconds 5 --repeats 1 --mipi-timeout-us 250
```

To isolate the effect on IMU spacing, leave legacy interpolation disabled and hold
the ROS packet interval constant. On Linux, the optional `--usb-urbnum` argument
accepts the path to the camera's USB request counter, for example
`/sys/bus/usb/devices/2-3/urbnum`. Check the port with `lsusb -t` first. The
counter measures submitted USB requests, not bytes or individual samples.

```bash
for timeout in 2000 250; do
    python3 run.py "$out/mipi-$timeout" --probe "$out/build/probe" \
        --modes intra --periods 1000 --mipi-timeout-us "$timeout" --seconds 30
done
```

Check `mipi_timeout_us` for the camera readback and compare `imu.repeated`,
`imu.interval_std_us`, `imu.regressions`, and `driver.cpu_pct` in each
`results.jsonl`. Interval standard deviation measures spacing variation.
It does not measure absolute synchronization error.

On the Micro, `imu_time_source` reports `usb_report` for independent IMU
timing, `event_frame` for earlier builds, or `interpolated` for the older
ROS estimator. Use `--modes imu` to check IMU delivery in a quiet scene
without requiring an event packet. Check the measured rate and maximum
`imu.callback_gap_us` as well as timestamp order. Omitting the event
subscriber by itself leaves the sensor running.

To compare batched and immediate IMU delivery on a Micro, run the following
with the updated fork. Keep the camera and scene fixed. For a second pair,
reverse the order and use new output directories.

```bash
for mode in no-low-latency-imu low-latency-imu; do
    python3 run.py "$out/$mode" --probe "$out/build/probe" --periods 1000 4000 \
        --modes intra standalone --mipi-timeout-us 250 --seconds 12 --repeats 1 "--$mode"
done
```

Check `low_latency_imu` in the results. The runner verifies that the driver
enabled the requested mode. The IMU fields `callback_gap_p999_us` and
`callback_gaps_over_4ms` measure the 99.9th percentile and number of gaps
over 4 ms between subscriber callbacks. Compare these with `interval_us`
for the spacing between timestamps inside the messages.

Add `--imu-rate-hz 1600` to request 1,600 Hz on both sensors and compare
with `--imu-rate-hz 800`. The profiler checks the driver's startup settings.
Compare `requested_imu_rate_hz` against `imu.rate_hz` for the actual callback
rate. The USB report rate can be lower than the requested sensor rate.

- `idle` runs the component without sensor subscribers. `intra` puts a C++
  subscriber to both streams on its single-threaded executor with intra-process
  communication enabled. `events` and `imu` each subscribe to only that stream.
  `estimate` requests legacy interpolation, which the updated fork skips.
- `dds` runs the same subscriber in another process. `standalone` replaces the
  component with the installed capture executable. Supply `--standalone PATH` to
  benchmark another build. The probe sums deltas to reconstruct the last event
  time. It performs no rendering or inference.
- `record` and `zstd` replace the subscriber with an external rosbag2 recorder
  of /events and /imu. The second selects the installed [MCAP chunk compression profile](../../dv_ros2_capture/config/mcap_zstd.yaml).
  Always check recorder logs for loss. A lack of warnings cannot establish
  lossless USB capture.
- `compare_mcap.py` loads a short bag into memory and rewrites the same messages
  with each storage configuration. It checks payload, order, topic and receive
  time after reading the uncompressed, Zstd Fastest and Zstd Default copies.
  The CPU times include Python bindings,
  metadata and closing the writer. They measure cached reads and writes,
  excluding a forced disk flush. They cannot predict sustained SSD bandwidth.
  Use `--check-only` to skip rewrites and stream the selected topics from disk.
  The checker keeps IMU times and per-packet offsets for one camera in memory.
  Use `--check-sensors` to run the same checks before the in-memory benchmark.
  Both modes check each packed `events` topic alongside the
  `imu` topic in the same namespace. It validates timestamps, packed coordinates,
  packet boundaries and finite IMU values. For a [two-camera bag](../../dv_ros2_capture/README.md#subscribe-and-record-the-pair)
  it checks that frame IDs are stable and distinct across cameras.
  It reports bag receive time minus the last sensor timestamp in each
  packet. Large excursions can reveal delivery stalls even with ordered
  sensor times. These differences include clock offsets.
  The exact timestamp match count depends on scene activity, filtering and
  IMU time offsets. It cannot measure physical sensor lag.

## Reading results

Each line of `results.jsonl` represents one run. The order reverses on alternate
repeats. The default warmup is 1.5 s after readiness. Process CPU is the sum of
per-thread scheduled runtime deltas divided by elapsed time, with 100% representing
one core. Threads that exit during the window are omitted. Thread names can be
shared, so their CPU times are summed. RSS is the end-of-window resident size.
`runs_s` counts scheduler dispatches per second. Recorder size and message rate
use the full recorded duration including warmup.

The probe saves callback timing to `samples.csv` after shutdown. Values are
microseconds, except for event count and the IMU flag. Summary arrays contain
minimum, median, p95, p99 and maximum. `dds_us` is the host time from the RMW
source stamp to callback entry, available on supported inter-process transports.
`age_first_us` and `age_last_us` compare callback entry to the sensor timestamps.
These include clock offset and drift and can be negative. For replay, ignore
absolute age entirely. `packet_span_us` is the last event time minus the first.
`callback_gap_us` describes burstiness. IMU repeats count equal adjacent stamps.
Event repeats compare adjacent packet boundaries only.
`warmup_imu` reports the samples, repeats and regressions seen before the CPU
window. Use `intra` for startup measurements. DDS discovery may miss the first
samples with an external subscriber.

## Calibration and playback regression check

From this directory, run `python3 check_calibration.py` in a sourced ROS 2
workspace with the sibling dv-processing checkout. It starts the standalone
executable three times with an isolated home directory, a dedicated namespace,
and the bundled DAVIS recording. It verifies playback exit, saved distortion
while rectification is active, TF direction and translation, and a known IMU
rotation and time offset after reloading the calibration. No camera is needed.

## Event-only replay

With Python dv-processing installed, generate deterministic packets with one
timestamp per millisecond, randomized pixel locations, and no camera or IMU.
Allow about 1 GiB for the largest uncompressed file. Keep the run shorter than
the recording, including warmup and subscriber discovery.

```bash
for n in 1000 5000 10000; do
    python3 generate_replay.py "$out/r$n.aedat4" --count "$n"
    python3 run.py "$out/load$n" --probe "$out/build/probe" --periods 1000 \
        --modes intra dds --seconds 3 --repeats 1 --aedat4 "$out/r$n.aedat4"
done
```

These cases include the AEDAT4 reader, packet conversion and ROS delivery.
Check the measured event rate before interpreting CPU. A slow replay can use
little CPU while falling behind. The codec test separately measures hot-buffer
costs using the thread CPU clock and seven timed trials per packet size.

## dv-processing camera readout

Build the [local checkout](../../README.md#building-with-the-local-dv-processing-checkout)
and install Google Benchmark (`libbenchmark-dev`). Run the following from
the workspace root. The three tests and the benchmark use generated data
and can run without a camera.

```bash
out=$(mktemp -d)
cmake -S src/dv-processing -B "$out/dv" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG" -DGIT_SUBMODULE=OFF \
    -DDVP_USE_SYSTEM_AEVEON=ON -DDVP_ENABLE_UTILITIES=OFF \
    -DDVP_ENABLE_TESTS=ON -DDVP_ENABLE_BENCHMARKS=ON
cmake --build "$out/dv" -j2 --target test-camera-buffers test-s5k231y-parser test-micro-imu benchmark-camera-readout
ctest --test-dir "$out/dv" --output-on-failure -R '^(camera-buffers|s5k231y-parser|micro-imu)$'
"$out/dv/benchmarks/parsers/benchmark-camera-readout" --benchmark_repetitions=3
```

For a stock 2.1.1 comparison on Ubuntu, compile the same benchmark in a
fresh shell using the packaged headers. Keep the compiler, optimization
flags and CPU affinity the same between runs.

```bash
g++-13 -std=c++23 -O2 -DNDEBUG $(pkg-config --cflags eigen3 opencv4 libusb-1.0) \
    src/dv-processing/benchmarks/parsers/camera-readout.cpp \
    -lbenchmark -lfmt -lopencv_core -pthread -lusb-1.0 -o "$out/stock"
"$out/stock" --benchmark_repetitions=3
```

`cameraQueue` includes input allocation, enqueue, dequeue, EventStore
construction and cleanup. The `decodeMicro` arguments are columns per
frame, group messages per column and trailing zero words per frame.
Each trial decodes 80 frames and checks the event count of the 79
completed frames. The last frame remains pending until the next starts.

For live comparisons use the [intra-process probe](#live-tests) from
each build in separate shells, alternating which runs first. Keep
`--periods 1000 --modes intra --mipi-timeout-us 250` fixed. Compare
event rates as well as CPU, since scene activity changes the parser workload.

### Checking USB transfer memory

On Linux with GCC or Clang, connect a 640 × 480 DVXplorer Micro and stop
other camera drivers. The following integration test opens the device
twice, changes the size and number of USB reads, and forces allocation
failure on the second open to exercise the heap fallback. It returns
early if there is no DVXplorerM or the first device uses the HD sensor.

```bash
cmake --build "$out/dv" --target test-usb-transfer-memory
ctest --test-dir "$out/dv" --output-on-failure -R '^usb-transfer-memory$'
```

For live results, add `--usb-urbnum /sys/bus/usb/devices/2-3/urbnum`
to the intra-process command, substituting the port reported by `lsusb -t`.
The counter includes both event and IMU requests. See the
[USB transfer comparison](REPORT.md#usb-transfer-optimization).
