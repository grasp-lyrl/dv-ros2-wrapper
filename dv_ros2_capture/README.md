# DV ROS Capture

This project contains a capture node that can is intended for live camera and aedat4 recording data publishing in ROS.

The node features:

- Publishing data from a live camera connected over USB.
- Playback data from an aedat4 file and publish it into ROS topics.
- Load and save calibration files using DV format.

# Running the node

The node will try to detect and open a camera connected through USB if no settings are provided.

Aedat4 playback will be performed if a path to an aedat4 file is set as the parameter "aedat4FilePath".

It is also possible to specify an exact camera to open using the "cameraName" parameter. Camera name consists of camera
model and a serial number concatenated by a '\_' symbol, e.g. "DVXplorer_DXA000001". In live mode, this will open only
the specified camera, in aedat4 playback it will filter data streams that were recorded from the specified camera only
that are available in the file.

Please see `config/settings.yaml` for a full list of available settings.

# Calibration files

Calibration files are stored under `~/.dv_camera/{cameraName}` directory. The node will try to find "active calibration"
file named `~/.dv_camera/{cameraName}/active_calibration.json` and will publish the calibration into `~camera_info`
topic. Active calibration is saved when a `set_camera_info` service is called.

This calibration can be overridden manually using the `cameraCalibrationFilePath` parameter, this parameter will not
replace the "active calibration" file, it only loads calibration from the given path instead.

If no calibration is provided or detected, the capture node will issue a warning message and publish "ideal" calibration
which assumes no distortion, central point as the center of the image pixel space, and focal length equal to the width
of the image.

# Multiple camera synchronization

Multi-camera setups connected with synchronization cables require synchronization signals to synchronize the data
streams. This can be achieved by setting up the launch files on which cameras need to be synchronized. This guarantees
the synchronization to happen at correct time, since all cameras need to be opened prior to sending synchronization
signal. Please refer `launch/synchronization.launch` file for details on how to set up the multi-camera synchronization.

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
isolated test with the standard rosbag2 recorder, start `capture.launch.py`
and run the following from the repository root. Stop recording with Ctrl+C.

```bash
ros2 bag record -s mcap -o timing --topics /events /imu
python3 scripts/dv_ros2_bag_to_h5.py -i timing -o timing.h5
python3 scripts/check_event_timing.py timing.h5
```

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

The driver subtracts the signed calibration offset from each IMU timestamp,
as specified in [ImuInfo](msg/ImuInfo.msg). Review calibrations that compensated
for the old addition. The driver preserves raw sample intervals by default
and warns if timestamps repeat or go backwards.

On the tested Micro, dv-processing 2.1.1 injects USB IMU samples using the
event parser's most recent timestamp. Multiple samples can share that time.
For live DVXplorerM cameras, the driver enables the MIPI timeout at startup
and reads it back to verify the setting. The default `mipiTimeoutUs: 250`
in [settings.yaml](config/settings.yaml) flushes event data more often during
low activity, which gives the parser a more recent timestamp for each IMU
sample. This increases USB request frequency and can increase CPU load.
It does not recover the exact acquisition time of a sample.
The first IMU samples can still share timestamps while the camera starts.
See the [measured CPU and timestamp tradeoff](../scripts/profile/REPORT.md#mipi-timeout-follow-up).

On Linux, the [local dv-processing build](../README.md#building-with-the-local-dv-processing-checkout)
uses 12 KiB USB reads for the 640 × 480 Micro. It requests a DMA buffer
for each endpoint and falls back to ordinary memory when needed. The
device timeout and ROS packet interval are unchanged. Larger USB reads
can delay updates to the timestamp used for IMU samples. See the
[USB measurements](../scripts/profile/REPORT.md#usb-transfer-optimization).

The MIPI timeout is independent of the `timeIncrement` packet interval
(1,000 µs) and the IMU output rates (800 Hz). It takes a positive integer
in microseconds and requires a restart to change. AEDAT4 playback and other
camera classes have no MIPI writes. To try the original 2,000 µs timeout
with the standalone node, run

```bash
ros2 run dv_ros2_capture capture_node --ros-args \
  --params-file "$(ros2 pkg prefix dv_ros2_capture)/share/dv_ros2_capture/config/settings.yaml" \
  -p mipiTimeoutUs:=2000
```

### Optional IMU interpolation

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
