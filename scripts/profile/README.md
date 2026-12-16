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

## Live tests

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
python3 compare_mcap.py "$out/base/01-record-1000/bag" --repeats 7
```

To isolate the effect on raw IMU spacing, leave estimation disabled and hold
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

- `idle` runs the component without sensor subscribers. `intra` puts a C++
  subscriber to both streams on its single-threaded executor with intra-process
  communication enabled. `events` and `imu` each subscribe to only that stream.
  `estimate` repeats `intra` with repeated-IMU timestamp estimation enabled.
- `dds` runs the same subscriber in another process. `standalone` replaces the
  component with the installed capture executable. Supply `--standalone PATH` to
  benchmark another build. The probe sums deltas to reconstruct the last event
  time. It performs no rendering or inference.
- `record` and `zstd` replace the subscriber with an external rosbag2 recorder
  of /events and /imu. The second selects [MCAP chunk compression](zstd.yaml).
  Always check recorder logs for loss. A lack of warnings cannot establish
  lossless USB capture.
- `compare_mcap.py` loads a short bag into memory and rewrites the same messages
  with each storage configuration. It checks payload, order, topic and receive
  time after reading both copies. The CPU times include Python bindings,
  metadata and closing the writer. They measure cached reads and writes,
  excluding a forced disk flush. They cannot predict sustained SSD bandwidth.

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
the workspace root. The two tests and the benchmark use generated data
and can run without a camera.

```bash
out=$(mktemp -d)
cmake -S src/dv-processing -B "$out/dv" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG" -DGIT_SUBMODULE=OFF \
    -DDVP_USE_SYSTEM_AEVEON=ON -DDVP_ENABLE_UTILITIES=OFF \
    -DDVP_ENABLE_TESTS=ON -DDVP_ENABLE_BENCHMARKS=ON
cmake --build "$out/dv" -j2 --target test-camera-buffers test-s5k231y-parser benchmark-camera-readout
ctest --test-dir "$out/dv" --output-on-failure -R '^(camera-buffers|s5k231y-parser)$'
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
