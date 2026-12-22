# DV ROS Capture

The capture node publishes live camera streams and AEDAT4 recordings in ROS 2.

The node features:

- Publishing data from a live camera connected over USB.
- Playback data from an aedat4 file and publish it into ROS topics.
- Load and save calibration files using DV format.

# Running the node

The node will try to detect and open a camera connected through USB if no settings are provided.

Aedat4 playback will be performed if a path to an aedat4 file is set as the parameter "aedat4FilePath".

For live capture, set `cameraName` to the bare USB serial (for example,
`DXUS0031`). An empty value opens the first available camera. For AEDAT4
playback use the full recorded name, such as `DVXplorerM_DXUS0031`.

Please see `config/settings.yaml` for a full list of available settings.

# Calibration files

The node reads `active_calibration.json` from
`~/.dv_camera/camera_calibration/{full_camera_name}/` and publishes the calibration
on `camera_info`. A successful `set_camera_info` call updates that file.

This calibration can be overridden manually using the `cameraCalibrationFilePath` parameter, this parameter will not
replace the "active calibration" file, it only loads calibration from the given path instead.

If no calibration is provided or detected, the capture node will issue a warning message and publish "ideal" calibration
which assumes no distortion, central point as the center of the image pixel space, and focal length equal to the width
of the image.

The saved camera intrinsics refer to raw pixels, even when publishing rectified
events. The IMU transform maps IMU points into the camera frame. In TF the
camera is the parent and the IMU is the child. Check existing TF consumers
and any calibration saved with earlier versions, which could transpose the
rotation and lose the translation when writing the calibration. A nonzero
translation affects TF, while accelerometer and gyroscope vectors use rotation
only. The sensor supplies no attitude estimate, so `orientation_covariance[0]`
is `-1` in each ROS IMU message.

## Two live cameras

Run this launch on its own so the single-camera driver leaves both devices available.

```bash
ros2 launch dv_ros2_capture dual_camera.launch.py
```

| USB serial | Events | IMU | Camera info | Camera and IMU frame IDs |
|---|---|---|---|---|
| `DXUS0031` | `/cam0/events` | `/cam0/imu` | `/cam0/camera_info` | `cam0/camera`, `cam0/imu` |
| `DXUS0034` | `/cam1/events` | `/cam1/imu` | `/cam1/camera_info` | `cam1/camera`, `cam1/imu` |

Each camera has its own reader, publisher threads and calibration services
(`set_camera_info`, `set_imu_info`, `set_imu_biases`) under its namespace.
The two nodes share one component container by default. This used less CPU
and memory in the [two-camera measurements](../scripts/profile/REPORT.md#two-live-cameras).
Relaunch after reconnecting a device in this mode. For independent recovery,
add `separate_processes:=true`. This starts two executables and retries each
three seconds after it exits, including when its serial is unavailable.

The assignments stay fixed across USB enumeration changes. Override them
for another rig or to use nested namespaces.

```bash
ros2 launch dv_ros2_capture dual_camera.launch.py \
  cam0_serial:=DXUS0031 cam0_ns:=rig/left \
  cam1_serial:=DXUS0034 cam1_ns:=rig/right
```

Both nodes start from [dual_camera.yaml](config/dual_camera.yaml). The default
IMU vectors are raw in each sensor's IMU frame. Each device uses its own
calibration directory. Check for the ideal pinhole fallback on first use.
To override one device, pass e.g. `cam0_config:=/absolute/path/left.yaml`
or `cam1_config:=/absolute/path/right.yaml`. Use the `/**` parameter key
as in the example below. Keep bias values specific to each device. The
launch sets the serial, live input and frame IDs after applying the files.

```yaml
/**:
  ros__parameters:
    cameraCalibrationFilePath: "/absolute/path/left.json"
    timeIncrement: 1000
```

**Timing.** The Micro driver maps USB IMU reports onto each device's own
event clock. The two Micros run independently. The launch provides no
hardware synchronization or inter-camera transform. Measure relative time
offset and drift using a common visual stimulus before fusing the streams.
On cameras that implement the dv-processing sync interface, the master
can list the full names of cabled followers in `syncDevices`. Set
`waitForSync: true` on those followers. Discovery uses `/dvs/discovery`
and advertises the service in each follower's namespace.

For troubleshooting DXUS0034 on the Orin NX, try the Micro's standard
2 ms MIPI timeout on that device only. The ROS packet interval stays
at 1 ms. This can increase event delivery latency. A 30 s test passed
with this setting, but the [USB fault](../scripts/profile/REPORT.md#usb-3-on-both-ports)
has no confirmed cause. The same override works with the dual EPA preview.

```bash
config="$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config"
ros2 launch dv_ros2_capture dual_camera.launch.py cam1_config:="$config/micro_2ms.yaml"
```

### Subscribe and record the pair

In another sourced shell, run the example subscriber for either namespace.

```bash
ros2 run dv_ros2_capture packed_subscriber --ros-args -r __ns:=/cam0
```

For high event rates, start the cameras and the recorder together. Choose
a new output directory each time. The optional `bag` argument starts a
separate uncompressed MCAP recorder with a 256 MiB cache and the installed
QoS overrides. It includes events, IMU, camera info and queue diagnostics
from each camera. Wait until rosbag2 reports all requested topics subscribed.

```bash
ros2 launch dv_ros2_capture dual_camera.launch.py bag:="$PWD/pair"
```

For 100 million events/s combined, see the
[driver throughput tests](../scripts/profile/REPORT.md#driver-throughput-up-to-100-million-events-per-second-per-camera)
and [optional Fast DDS and recorder settings](../scripts/profile/README.md#high-rate-transport-and-recording).
Allow more than 400 MB/s of sustained write bandwidth at that rate.

At 10 million events/s per camera, allow about 81 MB/s or 4.9 GB/min on
disk. At 20 million each, allow 161 MB/s or 9.7 GB/min. Check sustained
write throughput and free space. The launch follows custom namespaces.
For those, change the topic keys in a copy of `recorder_qos.yaml` and
pass `recorder_qos:=/absolute/path/to/copy.yaml`. Use
`extra_record_topics:="foo bar"` to include extra topics relative to
each camera namespace.

If the cameras are already running, start the recorder separately. Let
live subscribers settle first. This example uses the default namespaces.

```bash
config="$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config"
ros2 bag record -s mcap -o pair --max-cache-size 268435456 \
  --qos-profile-overrides-path "$config/recorder_qos.yaml" --topics \
  /cam0/events /cam0/imu /cam0/camera_info /cam0/diagnostics \
  /cam1/events /cam1/imu /cam1/camera_info /cam1/diagnostics
```

If storage is the priority, add `--storage-config-file "$config/mcap_zstd_default.yaml"`
before `--topics`. Zstd Default reduced size by 26% in one busy scene,
but occasionally delayed IMU recording by hundreds of milliseconds in
high-rate stress tests. Stop with Ctrl+C and check the loss summary. Run
`python3 scripts/profile/compare_mcap.py pair --check-only` from the repository
root. It streams each camera's topics from disk, checks that frame IDs stay
distinct and rejects recorded driver warnings, errors and stale input.
Use `--check-sensors` on short bags that fit in RAM to also benchmark
writing and reading across compression settings. Check
the reported receipt offsets for stalls even if the recorder reports zero
losses. These values include clock offsets and can be negative.

### Checking live input queues

```bash
ros2 topic echo /cam0/diagnostics --once
ros2 topic echo /cam1/diagnostics --once
```

Each live camera publishes a `diagnostic_msgs/msg/DiagnosticArray` once
per second with one entry per enabled stream. The hardware ID identifies
the device. For single-camera capture the default topic is `/diagnostics`.

| Keys | Meaning |
|---|---|
| `received_packets`, `received_samples` | Cumulative decoded input before filtering, publication or ROS subscriptions |
| `new_received_samples` | Samples decoded since the previous report, including startup in the first report |
| `queued_packets`, `capacity_packets`, `peak_packets` | Current, maximum allowed and highest observed queue occupancy |
| `overwritten_packets`, `overwritten_samples` | Lifetime totals evicted from the oldest end of the input queue |
| `new_overwritten_samples` | Overwritten since the previous report, including startup in the first report |

A sample is one event, IMU reading, frame or trigger. A new overwrite
produces a warning in the log and diagnostic status for that interval.
The next clean interval returns to OK and retains the totals. A stopped
capture component reports ERROR while it remains loaded. Totals start
over when a device is reopened. Use differences between reports over
matching intervals. Camera startup can precede discovery of subscribers.

With the default 1 ms packets, an enabled IMU that delivers no samples
for a full reporting interval raises STALE and logs an error. The status
clears when IMU samples resume. Longer batching intervals get at least
twice the configured packet interval. Quiet event or trigger streams alone
do not raise this alarm. Check the IMU entry on each camera even when
events are flowing. In a live test a camera was still listed at 5 Gb/s
and delivered events while its IMU had stopped. If this persists, stop
recording and reopen the camera. On Linux, the updated dv-processing
fork clears the Micro's USB interrupt endpoint before the first IMU read.
Confirm that `new_received_samples` on the IMU entry stays positive
before recording again. The driver does not reset USB mid-recording.

These counters cover dv-processing's input queues. They cannot detect
losses on the device or USB, nor losses after publication. Check subscriber
counters, message age and rosbag2 loss reports separately. If the driver
warns that `getBufferStatistics()` is unavailable, update the
[dv-processing fork](../README.md#building-with-the-local-dv-processing-checkout)
and rebuild the driver to enable queue diagnostics.

## Subscribing to events

Use `dv_ros2_msgs/msg/PackedEvents` on `events`. The driver publishes this
single stream for live subscribers and recording. Existing subscribers
compiled for `EventArray` need a type change even though the topic name is
unchanged. Rebuild all dependent packages and source the new installation.

For a standalone test, run these commands in separate sourced terminals.

```bash
ros2 launch dv_ros2_capture capture.launch.py
ros2 run dv_ros2_capture packed_subscriber
```

* [packed_subscriber.cpp](examples/packed_subscriber.cpp) reads each word directly
  and counts positive events. It needs only rclcpp and dv_ros2_msgs. Use
  `--ros-args -r events:=/neurofly1/events` for a namespaced camera.
* [packed_subscriber.py](examples/packed_subscriber.py) uses NumPy to process
  each packet in bulk. Run `python3 dv_ros2_capture/examples/packed_subscriber.py`
  from the repository root after sourcing your ROS workspace.
* [VisualizationNode](../dv_ros2_visualization/src/visualization_node.cpp)
  converts each packet to a `dv::EventStore` for the dv-processing slicer.
  Use this pattern for a consumer that already operates on an event store.

```cpp
using Packet = dv_ros2_msgs::PackedEventsMessage;
// Keep subscription_ as a node member of type rclcpp::Subscription<Packet>::SharedPtr.
subscription_ = create_subscription<Packet>("events", 100,
    [this](Packet::ConstSharedPtr packet) {
        slicer_.accept(dv_ros2_msgs::toEventStore(*packet));
    });
```

The [message definition](../dv_ros2_msgs/msg/PackedEvents.msg) specifies a
32-bit word per event. The header is the **first** event's timestamp. Legacy
EventArray used the last event. Start each packet at the header timestamp
and add each word's delta in microseconds. Equal event times are valid.
A gap over 2047 µs starts another packet. Each axis supports up to 1024 pixels.
The driver packs the events after optional noise filtering and undistortion.
The encoding itself is lossless and independent of CPU byte order through
ROS serialization of `uint32[]`.

### Recording and checking timestamps

The existing `driver.launch.py` recorder uses `events` and `imu`. For an
isolated recording with the standard rosbag2 recorder, start `capture.launch.py`
and run the following from the repository root. The installed MCAP profile
uses Zstd Fastest on 1 MiB chunks and retains message indexes for seeking.
Stop recording with Ctrl+C.

```bash
config="$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config"
ros2 bag record -s mcap -o timing --storage-config-file "$config/mcap_zstd.yaml" \
  --qos-profile-overrides-path "$config/recorder_qos.yaml" --topics /events /imu
python3 scripts/dv_ros2_bag_to_h5.py -i timing -o timing.h5
python3 scripts/check_event_timing.py timing.h5
```

Omit `--storage-config-file` and its value for uncompressed recording. This
profile applies to the command above. The external composable recorder has
its own settings.

For a short bag that fits in memory, run
`python3 scripts/profile/compare_mcap.py timing --check-sensors` to check
both streams directly and compare compressed and uncompressed storage on
identical messages. This check needs a sourced ROS workspace and NumPy.

The converter needs `scripts/requirements.txt` and recognizes both message
types. Each becomes the same `x`, `y`, `p`, `t` columns. Use sensor time
(the default) for both streams. Bag receipt times include USB buffering and
ROS scheduling. The timing check reports repeated IMU timestamps, decreasing
times, interval percentiles, and stream overlap. To compare two event groups
in one export, add `--reference legacy` with the other group's name.
For old EventArray bags set `event_format:=legacy` on
`monodepth_bag.launch.py` or the visualization component's `event_format`
parameter to `legacy`. The capture node always publishes packed events.

### DVXplorer Micro IMU

With the [updated local fork](../README.md#building-with-the-local-dv-processing-checkout),
the Micro publishes IMU data even when the sensor produces **zero events**.
The startup log confirms `DVXplorerM IMU uses USB report times mapped to the camera clock`.
The setup script and driver warn if you build with an earlier version that
still waits for an event frame to release IMU data.

The Micro's USB IMU report has no hardware acquisition timestamp. The fork
timestamps each report at the USB callback using a monotonic host clock.
The event endpoint sends device clock references even with no pixel activity.
The newest reference in each transfer aligns report times with the event
clock. Between references the host clock advances the timestamps. Before the
first reference the initial anchor comes from host system time. If callbacks
share a microsecond, the next stamp advances by at least 1 µs.

IMU delivery leaves any pending event frame intact.
The arrival times retain USB scheduling jitter and real gaps. The driver
does not generate missing samples or force an exact 800 Hz cadence. An IMU
stamp can fall between events. See the [quiet-scene test](../scripts/profile/REPORT.md#quiet-scene-imu-delivery).

The driver subtracts the signed [calibration offset](msg/ImuInfo.msg) from
each IMU timestamp. Recheck offsets calibrated with the old frame-based
timestamps. Measuring physical lag still requires a motion reference.
Other camera families and AEDAT4 playback keep their existing timestamps.

On Linux, the [local dv-processing build](../README.md#building-with-the-local-dv-processing-checkout)
uses 12 KiB USB reads for the 640 × 480 Micro. It requests a DMA buffer
for each endpoint and falls back to ordinary memory when needed. The
device timeout and ROS packet interval are unchanged. Larger USB reads
can delay camera clock references. See the
[USB measurements](../scripts/profile/REPORT.md#usb-transfer-optimization).

The driver sets and verifies the MIPI timeout (250 µs by default). A shorter
timeout can reduce clock reference delay at the cost of more USB requests.
The timeout is independent of the `timeIncrement` packet interval
(1,000 µs) and the IMU output rates (800 Hz). It takes a positive integer
in microseconds and requires a restart to change. AEDAT4 playback and other
camera classes have no MIPI writes. To try the original 2,000 µs timeout
with the standalone node, run

```bash
ros2 run dv_ros2_capture capture_node --ros-args \
  --params-file "$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config/settings.yaml" \
  -p mipiTimeoutUs:=2000
```

### Live packet delivery

**`lowLatencyImu` defaults to true** for the live Micro. With the updated
fork, each USB IMU report goes directly into the IMU queue and wakes its
ROS publisher. Look for `Immediate Micro IMU delivery enabled` at startup.
The event publisher still uses `timeIncrement`. Increasing that interval
can reduce event message frequency without adding an IMU batching delay.
The IMU sample rate and timestamp calculation stay the same.

Set `lowLatencyImu:=false` at startup to batch the IMU at `timeIncrement`
again. Older libraries fall back to that behavior with a warning. Direct
C++ users of the fork can call `camera.setImmediateImuDelivery(true)` and
`camera.waitForStream("imu", timeout)` before reading queued samples.

The separate `useQueueNotifications` option enables wakeups for **all** live
queues. Leave it false for timed event delivery. Neither option changes
AEDAT4 playback. See the [IMU delivery measurements](../scripts/profile/REPORT.md#immediate-imu-delivery)
for USB arrival times, subscriber gaps and CPU use.

### Shorter IMU report intervals

For the shortest measured gaps on the VGA Micro, request 1,600 Hz for
both accelerometer and gyroscope. With immediate delivery enabled, this
yielded about **1,000 reports/s** on the tested device. Its USB interrupt
interval is 1 ms. The capture does not contain 1,600 distinct measurements
per second. Keep the 800 Hz defaults if that distinction matters to your
estimator. Recheck noise and timing calibration after changing sensor rates.

```bash
ros2 run dv_ros2_capture capture_node --ros-args \
  --params-file "$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config/settings.yaml" \
  -p lowLatencyImu:=true -p imuAccelDataRate:=1600Hz -p imuGyroDataRate:=1600Hz
```

### Optional IMU interpolation

This legacy option applies to older dv-processing builds only. It cannot
release a stalled batch. With independent IMU timing, the driver logs a
warning and skips this extra buffering if the option is enabled.

The optional startup parameter `estimateRepeatedImuTimes` is available only
for live DVXplorer Micro capture. Enable it with
`ros2 launch dv_ros2_capture driver.launch.py estimate_imu_times:=true`
or `ros2 run dv_ros2_capture capture_node --ros-args -p estimateRepeatedImuTimes:=true`.
Record this setting with your experiment. Estimated stamps replace raw
stamps on `imu` and cannot be reversed from the bag.

The estimator holds a run of equal stamps for the next distinct timestamp
and distributes the samples uniformly over that half-open interval. It
keeps the first stamp. It falls back to raw times on a timeout (20 ms,
checked on capture ticks), large gaps, resets, or insufficient microsecond
resolution. Runs are flushed after 64 buffered samples. Expect additional
latency and some remaining duplicates during stalls or startup.

This estimates sample spacing. To measure physical time offset, record
repeated rotations in front of a high-contrast static scene, compare
event-derived angular velocity against the gyro in the same frame, and
validate the lag on a separate recording. Clock overlap alone cannot
establish that offset.
