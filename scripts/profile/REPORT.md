# DVXplorer Micro profile on Jetson Orin NX

For high-volume workloads see [driver throughput up to 100 million events/s per camera](#driver-throughput-up-to-100-million-events-per-second-per-camera).

See [immediate IMU delivery](#immediate-imu-delivery) for the current
`lowLatencyImu` default, including measurements with longer event packets.

See [quiet-scene IMU delivery](#quiet-scene-imu-delivery) for the updated
fork. All earlier measurements used the event-frame timestamp for IMU reports.

See the [live driver review](#live-driver-review) for the current standalone
executor, packet packing, optional queue notifications and timestamp checks.

The original 49 trials below used the 2,000 µs sensor timeout. For the
250 µs driver default, see the [MIPI comparison](#mipi-timeout-follow-up),
[parser measurements](#dv-processing-camera-readout) and
[USB transfer optimization](#usb-transfer-optimization).

**Keep the capture component and live consumers together.** At high
rates start with 1 ms packets and uncompressed MCAP. Test compression
separately if storage is the priority.

[49 individual trials](trials_orin.csv) · [Codec timings](codec_orin.csv) · [Reproduction instructions](README.md)

## Driver throughput up to 100 million events per second per camera

**100 million events/s total** worked in process on this Orin NX with either
one stream or a pair. Two streams at **100 million each** also kept up with
a minimal in-process consumer for 12 s, but incurred large delays across
processes and lost data during recording. The [individual runs](throughput_orin.csv)
include the measured input duration, peak queue occupancy, counts and CPU.
Use these as software measurements. Live USB capture at these rates is
unverified.

### Live delivery in the synthetic test

Each row used the same 1 ms packet interval and 800 simulated IMU reports/s
per stream. CPU is in cores. The in-process column includes a counter that
checks packet metadata without scanning the pixels. The decoder column is
part of the in-process total. Event age runs from the final simulated event
stamp in a packet to its callback. For two streams the table shows the
higher of the two p99 values.

| Streams × million events/s | Seconds | In-process cores | Decoder cores | Event age p99 | Received events | Largest input queue |
|---|---:|---:|---:|---:|---:|---:|
| 2 × 20 | 5 | 0.78 | 0.42 | 0.63 ms | 200 million | 1 / 256 |
| 1 × 100 | 20 | 1.27 | 0.89 | 0.98 ms | 2 billion | 2 / 256 |
| 2 × 50 | 15 | 1.60 | 1.05 | 0.98 ms | 1.5 billion | 5 / 256 |
| 2 × 100 | 12 | 2.68 | 1.78 | 1.29 ms | 2.4 billion | 6 / 256 |

All expected event packets and IMU samples arrived in these runs.
At 100 million events/s one decoder is close to occupying a full core.
Input density matters. At one event per group word, a single source used
0.97 cores for decoding over 5 s. At four events per group word it used
0.60 cores over 6 s. Those two encodings carry about 410 and 110 MB/s of
synthetic input respectively, before USB overhead. Both produce the same
400 MB/s of packed event words for ROS.

### Separate live subscriber

These 6 s runs used a reliable C++ counter in a separate process, with
no bag writer. The driver column includes the simulated input and the
publisher side of DDS. CPU figures are for the default Fast DDS settings.
All packet counts matched. Both processes used the same transport settings
in each run.

| Streams × million events/s | Driver cores | Subscriber cores | Default p99 | 16 MiB shared memory p99 |
|---|---:|---:|---:|---:|
| 1 × 100 | 1.45 | 0.27 | 4.35 ms | 1.97 ms |
| 2 × 50 | 1.79 | 0.40 | 61.94 ms | 2.62 ms |
| 2 × 100 | 3.06 | 0.60 | 130.31 ms | 42.19 ms |

For latency-sensitive consumers, prefer intra-process delivery. If processes
must be separate, try the [optional Fast DDS profile](../../dv_ros2_capture/config/fastdds_shm_16m.xml).
The 16 MiB setting is per participant. The test replaced the built-in
transports with UDPv4 and shared memory in an isolated local domain. It
left the ROS message format and reliability settings unchanged. Latency
depends on process scheduling, queue depth and the subscriber's work.
Each transport and rate combination here has one trial.

### Recording at high rates

At 100 million events/s, allow roughly **400 MB/s or 24 GB per minute**
for the packed event words alone. The uncompressed MCAP files including
IMU data used about 401 MB/s when all messages arrived. These tests used
a separate rosbag2 writer as the only subscriber to events and IMU.
The table uses the 16 MiB Fast DDS profile. Cache size is the
`--max-cache-size` setting on the recorder.

| Streams × million events/s | Seconds | Cache | Driver + recorder cores | Event p99 | Lost event packets | Lost IMU samples |
|---|---:|---:|---:|---:|---:|---:|
| 1 × 100 | 20 | 256 MiB | 1.49 + 0.71 | 2.06 ms | 0 | 0 |
| 2 × 50 | 30 | 256 MiB | 1.81 + 0.83 | 3.42 ms | 95 | 75 |
| 1 × 100 | 20 | 512 MiB | 1.48 + 0.76 | 2.86 ms | 0 | 0 |
| 2 × 50 | 30 | 512 MiB | 1.77 + 0.84 | 5.62 ms | 0 | 0 |
| 2 × 100 | 6 | 256 MiB | 3.20 + 1.49 | 120.54 ms | 667 | 536 |

The 30 s run with the 512 MiB cache wrote 12.03 GB containing 3 billion
events and 48,000 IMU samples. The largest event queue reached 12 of 256
packets. With the 256 MiB cache the recorder reported 170 lost messages,
including 4.75 million events. No dv-processing queue overflowed in either run.
Try the [512 MiB example](README.md#high-rate-transport-and-recording)
for this workload and verify on the target disk over the full intended
duration. The 256 MiB launch default is unchanged.

At 2 × 100 million events/s the 6 s input took 6.07 s to process, and
the recorder reported cache loss. With default DDS and the same cache,
another trial took 6.13 s and retained every event but missed 412 IMU
samples. Both runs fell behind. Even at 2 × 50 million events/s the
default DDS trial showed an IMU receipt delay up to 297 ms. Receipt delay
measures delivery relative to simulated time and does not indicate a
physical timestamp calibration error.

### How the rates were measured

ROS 2 Jazzy, Fast DDS, GCC 13 Release and the local dv-processing fork ran
in an isolated container on the eight-core Jetson Orin NX. A temporary
build of the capture component replaced camera opening with a synthetic
`CameraInputBase` and enabled the usual immediate IMU queue notifications.
One producer thread per stream fed the S5K231Y parser with precomputed
640 × 480 words in blocks up to 12 KiB, paced once per millisecond.
Each millisecond included five readouts, 500 columns per readout and
two events per group word unless specified. Four IMU reports were
injected every five milliseconds. The driver used its live queue,
clock, packing, diagnostics and publisher threads. Both nodes shared
one single-threaded executor. There was no filtering, undistortion,
tracking, physical USB transfer or application processing.

For each run, compare delivered counts against the requested rate times
duration per stream. The counters checked packet length, frame IDs and
stamp continuity. Bag checks also sampled time deltas at readout boundaries.
The CSV gives the worst per-stream latency and queue peak, summed counts,
and process CPU time divided by elapsed time. Decoder CPU includes input
pacing and enqueueing. Recorder CPU was sampled during capture and excludes
final flushing. Simulated time advances in 1 ms bursts and receipt offsets
can be slightly negative. These tests measure throughput and delivery
under load. They cannot verify USB bandwidth, per-pixel correctness,
sensor synchronization or hard real-time deadlines.

## Two live cameras

### USB 3 on both ports

After moving the cameras, sysfs reported 5 Gb/s on each port. Both
DVXplorer Micros ran together with the camera components, two EPA
trackers and a separate uncompressed MCAP recorder. Capture and EPA
used 124% of one core and 79 MiB PSS over a 12 s sample. This was a
quieter scene with no accepted quadrotor pose. The container had no
camera-specific calibration files.

| Camera | USB port | Recorded events/s | IMU reports/s | Input overwrites |
|---|---|---:|---:|---:|
| DXUS0031 | 2-1 | 1.04 million | 807.1 | 0 |
| DXUS0034 | 2-2 | 0.52 million | 788.5 | 0 |

The recorder subscribed to all twelve topics and all 139 MCAP chunks
were uncompressed. Event and IMU timestamps stayed ordered. Event
gaps of 40–57 ms occurred in the first 0.2 s on startup. No later
event gap exceeded 5 ms in this scene. The IMU intervals peaked at
5.7 and 6.6 ms. Median IMU timestamps were 1.15 and 1.72 ms ahead of
bag receipt respectively. Queue counters cover buffered packets after
decoding, so they cannot establish USB loss or absolute clock alignment.

In a later run, both input counters on DXUS0034 stopped advancing about
5 s after startup. EPA flagged stale input. The USB link still showed
5 Gb/s, the driver was running and neither queue had overflowed. Reopening
the camera brought events back, but its IMU stayed silent throughout a
38 s observation. The failure also occurred without EPA. A direct
dv-processing test saw no interrupt reports even after toggling the IMU
off and on. The camera reported both the accelerometer and gyro enabled.
The driver now checks for missing IMU samples separately from overflow.
With the fault present it flagged only the affected IMU as STALE.
USB endpoint status reported no halt. Clearing just interrupt endpoint
`0x81` on the idle camera restored 1,011 IMU samples in about 1.2 s.
The Linux Micro constructor now clears that endpoint before submitting
its first interrupt transfer. The source of the original stall remains
unknown.

After that change, both devices provided events and IMU reports on three
consecutive short opens each. DXUS0034 still stalled mid-run in two
further dual previews at 250 µs. Its IMU and EPA diagnostics both
reported STALE. In between, one 30 s run at a verified 2,000 µs on
DXUS0034 and 250 µs on DXUS0031 completed without queue overwrites or
tracker resets. It recorded 788.5 and 807.1 IMU reports/s respectively
with no repeated or decreasing timestamps. Both used 1 ms ROS packets.
On a later reopen, even a direct USB serial descriptor read failed.
Linux logged repeated descriptor timeouts (error -110) during an isolated
USB reset and disconnected the device. Automatic port recovery also
ended with "unable to enumerate USB device". The timeout comparison is
inconclusive. Check the second camera, its cable and port before relying
on the pair. Keep capture diagnostics in the bag so the sensor checker
can reject a stalled run even when the samples before the fault are valid.

### Earlier comparison of process layouts

Two DVXplorer Micros on this Orin NX produced about 14 million events/s
combined. `DXUS0031` negotiated 480 Mb/s and `DXUS0034` negotiated 5 Gb/s.
Both used 1 ms event packets, immediate IMU delivery, 800 Hz requested ODR
and a 250 µs MIPI timeout. An external ROS 2 Jazzy recorder subscribed to
events, IMU and camera info for both cameras using MCAP Zstd Fastest.

| Driver layout | CPU, % of one core | Proportional memory (MiB) | Runs with transport loss warnings |
|---|---:|---:|---:|
| Two components, one container | 57.6 | 54.9 | 0 of 4 |
| Two standalone processes | 61.6 | 74.3 | 2 of 4 |

Means cover four steady-state windows per layout, reversing order each time
the pair was repeated. The first two used 9 s samples, default subscription
QoS and a 64 MiB recorder cache. The second two used 8 s samples,
the namespaced QoS overrides and a 256 MiB cache. CPU is the change in
driver process user and system time divided by elapsed time. Memory is the
sum of driver PSS at the end of each window. Both exclude launch and recorder.
Each warning reported seven messages lost. Short tests and recorder counters
cannot establish lossless capture at the USB endpoint.

The [default launch](../../dv_ros2_capture/README.md#two-live-cameras) then
recorded 289,553,400 events and 32,483 IMU reports in 20.35 s. Neither
camera's timestamps regressed. Rates were 807.3 and 788.6 IMU reports/s.
IMU timestamps never repeated, though intervals reached 6.01 and 5.77 ms.
Median IMU stamps were 450 and 105 µs ahead of recorder receipt, respectively.
The relative offset between devices needs independent measurement.

When starting two standalone example subscribers during recording, one
run showed a temporary backlog on all six topics. Bag receipt trailed the
last event stamp by up to 355 ms and the IMU stamp by up to 460 ms.
Sensor timestamps remained ordered and the recorder reported no losses.
Repeating the test and starting the subscribers first in a separate run
both gave peak event offsets under 4.5 ms. The cause of the outlier is
unconfirmed. For timing-sensitive use, start subscribers early and monitor
message age in the consumer.

For a second, 14.35 s recording, re-encoding identical messages produced
821.8 MB uncompressed, 821.7 MB with Zstd Fastest and 607.0 MB with
[Zstd Default](../../dv_ros2_capture/config/mcap_zstd_default.yaml).
Five cached trials on the same 0.8 s clip from the first recording gave
the following median process CPU times including Python and MCAP I/O.

| MCAP profile | MB | Write (ms) | Read (ms) |
|---|---:|---:|---:|
| Uncompressed | 46.37 | 52.5 | 68.0 |
| Zstd Fastest | 46.36 | 77.5 | 67.4 |
| Zstd Default | 34.26 | 156.6 | 173.8 |

Zstd Default saved 26% here. Its live recorder used 45% of one core over
12 s and reported no transport losses. Compression depends on scene activity.
Use `compare_mcap.py` on a short representative bag before choosing a level.

## Where CPU time goes

CPU percentages are fractions of **one core**, so 10% means 100 ms of CPU
per second. The table uses the mean of two 4 s steady-state trials at
`timeIncrement=1000` µs, with a 1.5 s warmup and reverse order on the second pass.
The scene produced roughly 70–90 thousand events/s in these tests. IMU was
configured for 800 Hz. The driver ran both streams even when only one was consumed.

| Workload | Driver or composed process | External process | Total |
|---|---:|---:|---:|
| Component, no subscribers | 3.23% | — | 3.23% |
| In-process events only | 4.97% | — | 4.97% |
| In-process IMU only | 4.90% | — | 4.90% |
| In-process events and IMU | 5.46% | — | 5.46% |
| Same with IMU time estimation | 5.62% | — | 5.62% |
| Component and separate C++ subscriber | 7.87% | 3.99% | 11.86% |
| Standalone and separate C++ subscriber | 13.61% | 4.09% | 17.69% |
| Standalone executor prototype and separate subscriber | 7.43% | 3.62% | 11.05% |
| Component and external MCAP recorder | 8.55% | 5.81% | 14.37% |

At 1 ms with both subscribers in process, the camera thread took 1.90% of
one core, the executor including the subscriber 1.77%, the event publisher
0.71%, the IMU publisher 0.59% and the clock 0.47%. Driver RSS was about
39–43 MiB. With a separate subscriber, event and IMU publisher threads rose
to 2.46% and 2.02%. This makes process boundaries and message frequency
higher priorities than bit packing for this scene.

### Standalone executor experiment

The main thread in [main.cpp](../../dv_ros2_capture/src/main.cpp) consumed
6.09% of a core running `rclcpp::spin_some(node)` and sleeping every millisecond.
A temporary build used the following loop and reduced main-thread CPU to 0.17%.
Overall driver CPU fell 45% at similar delivered event rates. The prototype
retains the EOF check, with up to a 20 ms wait for an idle executor to notice
that capture stopped. The [playback test](README.md#calibration-and-playback-regression-check)
checks that the executable exits at AEDAT4 EOF.

```cpp
rclcpp::executors::SingleThreadedExecutor executor;
executor.add_node(node);
while (rclcpp::ok() && node->isRunning()) {
    executor.spin_once(20ms);
}
```

The component already has a persistent executor. This change targets only
the standalone executable. The current driver launch already enables
intra-process communication. Keep subscriber callbacks short and move expensive
work such as inference off that executor.

## Choosing a packet interval

The existing `timeIncrement` controls both sensor packetization and host
wakeups. These are means over two live trials per cell. Time columns
come from the separate subscriber. Packet span is the median time between
first and last events within each packet. Callback gap is the p95 time between
consecutive event callbacks. Neither measures physical sensor latency.

| Interval | Event packets/s | Composed CPU | Separate total | MCAP total | Packet span | Callback gap p95 |
|---:|---:|---:|---:|---:|---:|---:|
| 1 ms | 1,000 | 5.46% | 11.86% | 14.37% | 0.80 ms | 3.97 ms |
| 2 ms | 500 | 4.78% | 9.97% | 11.04% | 1.80 ms | 4.01 ms |
| 4 ms | 250 | 4.36% | 8.69% | 9.79% | 3.80 ms | 4.04 ms |
| 8 ms | 125 | 3.59% | 7.99% | 8.82% | 7.81 ms | 8.11 ms |

**Try 2 ms first.** It cut combined external recording CPU by 23% and halved
event packet frequency. Try 4 ms for recording if the extra buffering is
acceptable. Keep 1 ms if each algorithm needs the shortest possible packet.
The 8 ms setting saved less than another percentage point of recording CPU
versus 4 ms and doubled p95 callback gaps. Scene activity varied, especially
during the 8 ms recording tests (130–181 thousand events/s). These figures
come from short tests and will vary with the scene.

At 1 ms the in-process run used about 4,479 scheduler dispatches/s. At 4 ms
it used 2,228. The [live driver review](#live-driver-review) measures how
queue notifications affect dispatches and callback gaps at 1 ms.

## Recording size, speed and integrity

Rewriting the **same** 9,968 messages (5.512 s, 405,996 events, 4,452 IMU
samples) gave these median results over seven trials with rosbag2_py.
Times are CPU milliseconds for the entire short bag including Python overhead.

| Storage | MCAP bytes | Write CPU | Read CPU |
|---|---:|---:|---:|
| Default | 3,747,342 | 22.13 ms | 28.76 ms |
| [Zstd Fastest, 1 MiB chunks](../../dv_ros2_capture/config/mcap_zstd.yaml) | 1,909,249 | 29.92 ms | 32.51 ms |

Zstd saved **49%** with about 7.8 ms extra write CPU and 3.7 ms extra read CPU
per test bag. The round trip preserved every CDR payload, topic, receive
timestamp and message order. Reads were cached. This test excluded SSD
flush time, image streams and other robot topics. On this scene IMU represented
44% of uncompressed CDR bytes, so compression benefits more than just events.

Live rosbag2 runs averaged 0.678 MB/s uncompressed and 0.343 MB/s compressed
at 1 ms without QoS overrides. Combined CPU was 14.37% and 14.31%, a difference
too small to distinguish in these trials. With the workspace recorder QoS
and Zstd, total CPU averaged 14.55% at 1 ms and 10.35% at 4 ms.

**Investigate recording loss before relying on completeness.** In four of
six 1 ms runs the recorder reported one transport-layer message lost, including
both runs with the workspace QoS. No such warning appeared in eight runs at
2–8 ms. No recorded event packet start gap exceeded 1.5 times the configured
period in these active scenes. That check cannot identify a missing IMU sample
or a drop before the first recorded message. The warnings were reported at
shutdown without topic or loss time. Add per-stream counters at capture and
recording, compare the overlapping interval, then repeat a longer test with
the actual recorder, images and storage device. The measurements do not
establish a cause or prove that larger packets prevent loss.

## Timestamp findings

A 60 s separate-process run delivered 4,226,292 events in 59,994 packets and
48,426 IMU samples. DDS source stamp to callback entry was 60 µs median,
128 µs p95 and 220 µs p99 for event packets. The largest observed gap from
DDS source stamp to callback was 5.89 ms. The IMU median was 61 µs.
These numbers exclude acquisition and most camera-side buffering.

- **Clock offset changed.** Median callback time minus last event time moved
  from 0.33 ms in the first five seconds to 2.00 ms in the last five.
  About 23.5% of packets had a last event timestamp ahead of callback time.
  IMU age moved from 1.94 to 4.13 ms. There were no decreasing packet start
  or IMU timestamps. Host load, clock mapping and buffering can all affect
  these comparisons. Do not fit a fixed correction from arrival time alone.
- **IMU timestamps repeated in the original build.** 33,623 of 48,425 adjacent raw IMU
  intervals were zero. At 1 ms in the short composed trials, estimation removed
  repeats but median apparent IMU age went from 1.90 to 4.58 ms. Keep raw
  times available for calibration. Validate physical alignment with a common
  motion signal and log sensor time, USB arrival and host monotonic time
  before changing dv-processing.

## Higher rates and codec cost

One 3 s synthetic replay per cell, event-only AEDAT4, 1,000 packets/s.
The random pixels in each packet shared a timestamp. Both modes delivered
the target rate within 0.1% in the measured window, with consecutive packet
timestamps 1 ms apart. These are cached file tests, excluding USB, IMU,
storage writes, rendering and inference.

| Replay rate | Composed CPU | Driver with DDS | DDS subscriber | Separate total |
|---:|---:|---:|---:|---:|
| 1 M events/s | 5.97% | 7.01% | 5.25% | 12.26% |
| 5 M events/s | 11.60% | 13.43% | 6.76% | 20.19% |
| 10 M events/s | 17.24% | 18.79% | 6.09% | 24.88% |

In the isolated [codec test](codec_orin.csv), packing 64 events took 0.34 µs
per packet. Serializing and deserializing took 1.72 and 1.78 µs. At 1,024
events, packing took 4.83 µs, constructing an event store took 3.07 µs and
scanning words for polarity and time took 1.04 µs. Scan packed words directly
when possible. For high-rate algorithms that require an event store, consider
a shared native store inside one component only after measuring the full
algorithm. At 10 million events/s, even eliminating a 4.8 ns/event pack
would save at most about 4.8% of one core for one encoding pass.

## Test conditions and scope

Measured on 2026-12-16 with a 640 × 480 DVXplorer Micro, an eight-core
Jetson Orin NX (Cortex-A78AE, up to 1.984 GHz), ROS 2 Jazzy, Fast DDS and
dv-processing 2.1.1 in a temporary container. The driver was built with
`-O2 -DNDEBUG` and temporary thread names for CPU attribution. Original
settings disabled noise filtering, undistortion, frames and triggers.
The subscriber used reliable QoS and summed deltas to find the last timestamp.
The custom composable recorder was unavailable. All recording tests used
the external rosbag2 CLI. The long timing run overlapped compilation on
other cores for part of the minute. Its CPU figure is excluded from comparisons.

The trial CSV uses `base` for 1 ms tests, `sweep` for 2–8 ms, `prototype` for
the temporary executor, `drift` for the long run, `final` for the QoS checks
and `loadN` for N events per synthetic packet. CPU columns use percent of one
core. The driver column includes the subscriber for in-process tests.
Bag rates use whole-file counts and elapsed time. Empty fields are unmeasured.

## MIPI timeout follow-up

The new default changes sensor transfer timing independently of the ROS packet
interval. To isolate that change, the ROS component and in-process subscriber
ran at a fixed 1 ms packet interval with both IMU rates set to 800 Hz and
interpolation disabled. Four 6 s trials followed the order 2000, 250, 250,
2000 µs. Each excluded a 1.5 s warmup. The camera confirmed the requested
timeout on every open.

| Sensor timeout | Repeated IMU intervals | Interval standard deviation | CPU, one core | USB requests/s |
|---|---:|---:|---:|---:|
| 2,000 µs | 6,732 / 9,686 | 1,874 µs | 5.97% | 1,175 |
| 250 µs | 0 / 9,685 | 462 µs | 11.95% | 3,952 |

Both delivered about 807 IMU samples/s. Event traffic varied from 85,000 to
141,000 events/s. In the two runs closest to 110,000 events/s, CPU was 5.86%
and 12.16% respectively. USB figures are Linux request counts for the whole
camera, not bandwidth measurements. Each short 250 µs trial had eight repeated
intervals during warmup. Raw samples are preserved, including those at startup.

The shorter timeout reduced interval variation by about 75%. Absolute
IMU-to-event time error still requires an independent reference. The older
packet interval sweep used the original sensor timeout, so its CPU numbers
should not be extrapolated to the new default.

A separate 60 s ROS trial with the new default and interpolation disabled
delivered 48,431 IMU samples after warmup. None of the 48,430 intervals
were zero or negative. The interval standard deviation was 461 µs, with
a median of 1,005 µs and a p95 of 2,042 µs. Eight intervals repeated during
the initial 1.5 s warmup. The composed process used 11.2% of one core at
about 76,300 events/s and 3,951 USB requests/s.

## dv-processing camera readout

The local 2.1.1 checkout moves packets out of the camera queues, avoids
formatting disabled USB debug messages and changes the 640 × 480 S5K231Y
parser. It skips blocks of zero MIPI padding and visits only populated
64-bit words in each column, keeping OFF events before ON events and
ascending rows within each polarity. The 960 × 720 parser is unchanged.

### Isolated tests

A two-second capture contained 51,519,488 bytes of USB data, of which
95.4% of the words were padding. Replaying the same bytes with a 1 ms
packet interval took 22.60 ms of CPU with stock headers and 12.62 ms
locally, a 44% reduction. Values are medians of four runs of five passes
on one Orin NX core. The comparison checked all 377,838 emitted events
in 1,999 packets using both normal and flipped axes. Packet boundaries,
order, coordinates, polarity and timestamps relative to the parser's
initial clock offset matched, even with different USB chunk boundaries.
The final uncommitted frame was excluded on both sides.

The [standalone benchmarks](README.md#dv-processing-camera-readout) below
used GCC 13, `-O2 -DNDEBUG` and medians of six measurements per variant on
one core. Queue times cover one packet. Decoder times cover 80 synthetic
frames, with 79 completed. The densest case shows a small decoder slowdown.
These tests time individual stages, so their relative improvements cannot
be added together.

| Operation | Stock 2.1.1 | Local | CPU time change |
|---|---:|---:|---:|
| Queue, 100 events | 0.398 µs | 0.276 µs | −31% |
| Queue, 1,000 events | 1.396 µs | 0.742 µs | −47% |
| Queue, 10,000 events | 23.15 µs | 8.99 µs | −61% |
| Decode, 140 events/frame with padding | 0.631 ms | 0.282 ms | −55% |
| Decode, 140 events/frame without padding | 0.288 ms | 0.193 ms | −33% |
| Decode, 9,600 events/frame | 3.951 ms | 3.930 ms | −0.5% |
| Decode, 32,000 events/frame | 11.43 ms | 11.74 ms | +2.7% |

### USB and parser timing

In a separate direct-camera probe, temporary timers measured elapsed time
inside callbacks, including any preemption. Four 4 s trials per variant at
250 µs gave the following mean durations. Timers were nested. The parser
includes queue insertion and the data callback includes parsing and USB
resubmission. Resubmission figures cover both endpoints.

| Operation | Stock 2.1.1 | Local |
|---|---:|---:|
| Entire USB data callback | 9.86 µs | 8.09 µs |
| Parser | 3.92 µs | 2.28 µs |
| Entire IMU endpoint callback | 6.08 µs | 5.72 µs |
| IMU decode and injection | 0.22 µs | 0.22 µs |
| USB resubmission | 5.43 µs | 5.57 µs |

USB resubmission is now the largest measured part of the data callback.
The camera delivered about 189,500 and 181,500 events/s respectively, so
the identical-input replay is the cleaner parser comparison. Profiling
timers were confined to temporary header copies.

### ROS 2 live comparison

The [eight trials](readout_orin.csv) used uninstrumented ROS 2 Jazzy
components on the same Jetson Orin NX with the same DVXplorer Micro.
Each trial had a 1.5 s warmup and 6 s measurement. We alternated the
order of stock and local builds across four pairs. The probe consumed
both streams in process. The device confirmed 250 µs MIPI timeout,
the packet interval was 1 ms, both IMU rates were set to 800 Hz and
timestamp estimation was disabled. The table shows means per build.

| Metric | Stock 2.1.1 | Local |
|---|---:|---:|
| Driver and subscriber CPU, one core | 12.00% | 10.96% |
| Camera thread CPU, included above | 5.78% | 5.17% |
| Events/s | 178,300 | 179,612 |
| Event packets/s | 1,000 | 1,000 |
| USB requests/s | 3,951 | 3,951 |
| IMU samples/s | 807.2 | 807.1 |
| IMU interval standard deviation | 463 µs | 462 µs |
| Repeated or backward IMU intervals | 0 / 19,369 | 0 / 19,366 |

The composed process used 1.04 percentage points less of one core, an
8.6% relative reduction in this scene. The camera thread accounted for
0.61 percentage points of the difference. The live scene and scheduling
varied between trials. All four pairs favored the local build. No backward
event packet boundaries were observed.

The patch preserves the Micro's existing timestamp source. In both builds
the last event in a packet was typically about 2.2 ms ahead of the host
callback clock and the IMU sample about 1.8 ms ahead. These apparent ages
include device-to-host clock offset and delivery time. They cannot establish
absolute sensor synchronization or justify a fixed IMU correction.

## USB transfer optimization

On Linux the 640 × 480 DVXplorer Micro now requests 12 KiB per bulk
transfer before acquisition starts. Other sensor models retain their
previous settings. This size matches the observed burst pattern on the
Orin NX at a 250 µs MIPI timeout. With 8 KiB reads, successive callbacks
often arrived about 480 µs apart and then two callbacks arrived nearly
together. At 12 KiB the camera typically delivered one callback every
480 µs. Increasing to 16 or 24 KiB produced some zero IMU intervals
during the exploratory sweep, so those sizes were excluded.

The driver keeps 32 event transfers and eight interrupt transfers in
flight. It requests one [libusb DMA allocation](https://libusb.sourceforge.io/api-1.0/group__libusb__asyncio.html)
per endpoint and gives each transfer a separate region. If a mapping fails,
that endpoint uses heap buffers. The default event buffer capacity grows
from 256 to 384 KiB. The interrupt allocation requests 2 KiB. A live
Linux test exercises resizing, normal release and forced heap fallback.
Separate checks forced each mapping to fail independently and rejected
all initial bulk submissions. All successful mappings were released.

### Direct-camera comparison

Both variants include the earlier packet and parser optimizations. The
[direct trials](usb_direct_orin.csv) used temporary timers in a C++ probe,
four 4 s measurements per variant after 1.1 s of warmup. The scene was
more active than in the previous profile. Compare within this experiment.
Each event was checked for nondecreasing time and in-range coordinates.
No invalid events, repeated IMU times or backward IMU times were observed.

| Mean per trial | 8 KiB heap | 12 KiB DMA |
|---|---:|---:|
| Events/s | 1,840,821 | 1,874,715 |
| Event USB completions/s | 3,144 | 2,096 |
| Event endpoint MB/s including padding | 25.8 | 25.8 |
| Event transfer resubmission | 4.89 µs | 3.99 µs |
| Interrupt transfer resubmission | 5.06 µs | 3.95 µs |
| Total time in both resubmission calls per second | 19.46 ms | 11.55 ms |
| Total time in parser per second | 33.83 ms | 36.63 ms |
| USB thread CPU, one core | 7.52% | 6.23% |
| Entire direct probe CPU, one core | 8.28% | 7.01% |

Elapsed time inside resubmission fell 41% per second across both endpoints.
The parser spent slightly more time reading these buffers. The direct
probe used 15% less CPU overall. Callback durations include preemption,
while the CPU percentages use the process and thread CPU clocks.
The direct probe included instrumentation unavailable in the ROS builds.

### ROS 2 comparison with the new USB buffers

The [eight live trials](usb_ros_orin.csv) compared the previous local build
with the new USB buffers. Both included the queue and decoder changes.
The same Jetson Orin NX and DVXplorer Micro ran ROS 2 Jazzy with an
in-process subscriber, a 250 µs MIPI timeout and a 1 ms packet interval.
Each build ran four times for 6 s after a 1.5 s warmup. The order was
reversed across pairs. Timestamp estimation remained disabled.

| Metric | 8 KiB heap | 12 KiB DMA |
|---|---:|---:|
| Composed process CPU, one core | 14.44% | 13.13% |
| Camera thread CPU, included above | 7.43% | 6.00% |
| USB requests/s across both endpoints | 3,951 | 2,903 |
| Events/s | 1,822,625 | 1,813,009 |
| Event packets/s | 1,000 | 1,000 |
| IMU samples/s | 807.0 | 807.1 |
| IMU interval standard deviation | 460 µs | 464 µs |
| Repeated or backward IMU intervals | 0 / 19,365 | 0 / 19,366 |

The composed process used 9.1% less CPU, and the camera thread used
19.2% less. All four pairs favored the new build. USB request count
fell 26.5%. The live scene varied by about 0.5% in mean event rate.
There were no backward event packet boundaries. Monotonic timestamps
alone cannot demonstrate lossless capture or physical IMU alignment.
This build still used the last event parser timestamp for IMU reports.

## Live driver review

On 2026-12-18 a 640 × 480 DVXplorer Micro ran on the Jetson Orin NX with
ROS 2 Jazzy and GCC 13 Release builds. The baseline used wrapper `5865492`
and dv-processing `2e7cec0b`. Both builds used a verified 250 µs MIPI
timeout, 1 ms packets, 800 Hz accelerometer and gyro settings, and raw
IMU timestamps. Both sent one packed `events` topic and `imu`.

The [48 live trials](review_orin.csv) cover two comparisons. Each alternated
the build order across four pairs, with 1.5 s of warmup and 5 s of sampling
per run. Each row below averages four runs. The `notify` comparison used
a build with queue notifications enabled. The `timed` comparison used
the final default. Compare each to its own baseline. Scene activity and
the phase between polling and USB completions vary across launches.

### CPU and callback timing

CPU is a percentage of one core. The in-process number includes the
subscriber. The other rows show driver CPU alone. Gaps are the mean of
the per-run p99 intervals between event callbacks.

| Read mode and workload | Original CPU | Updated CPU | Original p99 | Updated p99 |
|---|---:|---:|---:|---:|
| Timed, in process | 9.53% | 9.64% | 2.01 ms | 1.03 ms |
| Timed, standalone | 17.65% | 10.88% | 2.01 ms | 1.05 ms |
| Timed, component over DDS | 10.90% | 11.37% | 1.77 ms | 1.29 ms |
| Notifications, in process | 9.32% | 9.24% | 2.00 ms | 1.44 ms |
| Notifications, standalone | 17.15% | 12.09% | 1.76 ms | 1.45 ms |
| Notifications, component over DDS | 11.57% | 12.88% | 2.01 ms | 1.45 ms |

The standalone executable now keeps one executor alive. Its CPU use fell
38.3% at nearly identical rates of 185,568 and 185,573 events/s. Including
the separate subscriber, total CPU fell from 24.70% to 17.78% of one core.
In-process CPU changed little. Queue notifications reduced in-process scheduler dispatches
from 7,051 to 6,128 per second, but p95 event gaps rose from 1.27 to 1.43 ms
and the component used more CPU with a separate subscriber. Timed reads
remain the default. Callback intervals depend on host scheduling and cannot
establish acquisition latency.

For 1,024 events, the median packing time in the separate `-O2` codec test
fell from 4.84 µs using the original EventStore to 2.97 µs using live packet
storage directly. Filtered and replayed events still use EventStore, which
took 5.18 µs in the updated test. These timings exclude ROS and USB.

### Raw sensor time and calibration

The configured 800 Hz streams delivered about 807 IMU samples/s. Across
the four timed in-process starts, warmup had 32 repeated intervals on the
baseline and zero after configuring the sensor earlier. External subscribers
can miss startup. The updated timed build had no repeated or backward IMU
times over 48,415 steady-state intervals. Neither build had backward event
packet boundaries. Spacing still varied by roughly 460 µs standard deviation.
Host callback times were often earlier than sensor stamps by around 2 ms.
Clock offset affects this difference, so it cannot be used as latency.

Two short live bags contained 3,106,081 events and 13,761 IMU samples in
total. Every decoded pixel was in range. Neither stream went backwards.
The recorder reported no transport losses.
All 13,757 IMU stamps inside the event time ranges matched an event stamp.
That version assigned IMU reports the latest event parser time. These checks
verify the shared timestamp source. They cannot exclude dropped USB data
or measure the delay between physical motion and the IMU report.

The [calibration check](README.md#calibration-and-playback-regression-check)
matched 3,766 replayed samples with a known 90° rotation and 1,234 µs
offset after saving and reopening. It also checked camera-to-IMU TF frame
names, translation and preservation of raw lens distortion during rectification.
This used a DAVIS recording and isolated calibration files.

### Indexed MCAP recording

The [comparison tool](compare_mcap.py) rewrote the same 15,402 messages
seven times per format. It verified every CDR payload, topic, receive
timestamp and message order. The medians include Python overhead and
cached I/O, excluding forced disk flushes.

| Configuration | MCAP bytes | Write CPU | Read CPU |
|---|---:|---:|---:|
| Default | 9,282,893 | 36.23 ms | 47.01 ms |
| [Zstd Fastest, 1 MiB chunks](../../dv_ros2_capture/config/mcap_zstd.yaml) | 6,619,329 | 48.93 ms | 50.69 ms |

The indexed Zstd profile saved 28.7% in this scene at an additional
12.70 ms of write CPU and 3.68 ms of read CPU per bag. These costs
and the compression ratio vary with scene activity.

## Quiet-scene IMU delivery

On 2026-12-19 we tested the same VGA DVXplorer Micro and Jetson Orin NX
with 800 Hz accelerometer and gyro settings, a 250 µs MIPI timeout and
1 ms packets. A temporary test program changed the camera crop from full
frame to one pixel, then 8 × 8 pixels and back. No flash settings changed.
The USB probe counted sensor frame starts separately from ROS event packets.

### Device measurements

With the earlier fork, 3,552 IMU reports arrived during a 4.399 s gap
between event frames. **Zero reached the reader during the gap.** In a
subsequent sparse window, 2,166 of 2,356 IMU intervals were zero. The USB
interrupt endpoint was still active, but the parser needed a new event
frame to update its timestamp and commit the shared buffer.

The updated fork delivered all 2,972 reports during a 3.684 s frame gap.
In a separate test the camera started with the one-pixel crop. The reader
received all 1,043 IMU reports before the first event frame, about 1.30 s
after the first bulk transfer. Neither full run had a repeated or backward
IMU timestamp. The event endpoint delivered clock references in groups
about 4 ms apart during quiet periods.

The parser pairs the newest unwrapped reference in a transfer with its
monotonic host receipt time. Delayed transfers make the observed offset
smaller, so it tracks the largest recent offset and allows it to fall by
1 µs per millisecond of device time. Each IMU callback uses this mapping.
The batched IMU queue has its own deadline and a 256-sample limit. Event timestamps
still come from the sensor, including columns pending during quiet periods.

### ROS 2 subscriber measurements

A separate C++ subscriber recorded both streams through the crop transitions.
The table excludes 300 ms after each change and 100 ms before the next.
The two isolated runs contained 21,815 IMU samples overall, with zero
repeated or backward stamps and zero backward event packet boundaries.

| Delivery and crop | Duration | Events | IMU samples | IMU Hz | Longest IMU callback gap |
|---|---:|---:|---:|---:|---:|
| Timed, one pixel | 5.604 s | 0 | 4,523 | 807.06 | 4.70 ms |
| Timed, 8 × 8 | 2.805 s | 177 | 2,264 | 807.34 | 3.06 ms |
| Notifications, one pixel | 5.608 s | 0 | 4,527 | 807.20 | 7.29 ms |
| Notifications, 8 × 8 | 2.805 s | 169 | 2,264 | 807.34 | 2.08 ms |

After a final rebuild, the one-pixel crop produced two event packets. In
the longest gap between event callbacks (3.235 s) the subscriber received
2,611 IMU samples, with a maximum callback gap of 2.16 ms. All 10,907 IMU
stamps across the complete run increased.

An earlier run overlapped another ROS playback test and showed one 335 ms
pause at the subscriber. IMU timestamps continued to advance during that
pause and queued messages followed. The isolated runs did not reproduce it.
Independent timestamping cannot guarantee delivery deadlines under load.

The observed 16-byte IMU reports contain no acquisition timestamp. USB
report spacing still had about 426 µs standard deviation. Exact matches
between IMU and event stamps are no longer expected. A physical motion
reference is still needed to calibrate sensor lag. The HD sensor format
was covered by generated parser tests only.

## Immediate IMU delivery

The earlier **4.44 ms** maximum was a gap between two reads in one direct
camera run. It combined the interval between reports and any delay in
delivering them. Timestamp error needs a separate physical reference.

The new ROS default sets `lowLatencyImu` to true on the Micro. Each USB
report enters the IMU queue immediately and wakes the IMU publisher. The
driver retains timed event reads by default. The timestamp calculation,
800 Hz accelerometer and gyro settings, and 250 µs MIPI timeout are unchanged.

### Delay from USB receipt to a direct read

On 2026-12-19 a temporary C++ probe on the same Jetson measured each IMU
callback, parser commit and camera read with the same steady clock. It
matched the resulting timestamps one for one. Each trial used the full
sensor followed by a one-pixel crop, then restored the full frame.
Each phase ran for 3.5 s. We excluded 300 ms at the start and 20 ms at
the end. Two trials per configuration ran in opposite order.

| Scene and reader | Samples | Median | p99 | Maximum |
|---|---:|---:|---:|---:|
| Full frame, 1 ms batches and polling | 5,132 | 765 µs | 810 µs | 817 µs |
| Full frame, immediate and waiting on the IMU queue | 5,134 | 5 µs | 13 µs | 42 µs |
| One pixel, 1 ms batches and polling | 5,134 | 204 µs | 257 µs | 476 µs |
| One pixel, immediate and waiting on the IMU queue | 5,136 | 5 µs | 11 µs | 30 µs |

The polling delay depends on the phase of the timer relative to the USB
interrupts. Most of the improvement in these runs came from waking on
arrival. In a separate run during compilation, USB callbacks themselves
paused for 7.08 ms and caught up in a burst. The old parser then held some
reports for up to another 1.91 ms. Immediate delivery removes that batching
delay. It cannot guarantee a bound on USB dispatch or ROS scheduling.

### ROS IMU callback gaps at 800 Hz

The [paired ROS trials](imu_delivery_orin.csv) alternated batched, immediate,
immediate and batched delivery. Each trial measured a separate subscriber
for 12 s during the crop transitions, then an in-process subscriber for
4 s each at two event packet intervals. All runs used 1.5 s of warmup.
The table pools callback intervals within each pair. CPU is mean percent
of one core, including the subscriber only for the in-process runs.

| Workload | IMU delivery | p99 gap | p99.9 gap | Max gap | Gaps over 4 ms | CPU |
|---|---|---:|---:|---:|---:|---:|
| In process, 1 ms events | Batched | 2.01 ms | 2.99 ms | 3.01 ms | 0 | 9.51% |
| In process, 1 ms events | Immediate | 2.02 ms | 2.05 ms | 4.90 ms | 1 | 11.60% |
| In process, 4 ms events | Batched | 7.94 ms | 7.99 ms | 22.55 ms | 167 | 5.91% |
| In process, 4 ms events | Immediate | 2.02 ms | 2.10 ms | 10.79 ms | 1 | 8.32% |
| Standalone, 1 ms events | Batched | 2.02 ms | 2.07 ms | 3.04 ms | 0 | 6.85% |
| Standalone, 1 ms events | Immediate | 2.02 ms | 2.08 ms | 5.44 ms | 2 | 7.16% |

With 1 ms event packets, immediate delivery reduced the time spent waiting
in the driver but cost extra CPU and did not improve the worst callback
gap. With 4 ms packets it substantially reduced IMU bursts. The only
change to timestamp handling was when a stamped sample left the queue.
There were no repeated or backward IMU timestamps. These short runs
cannot predict worst-case scheduling delays.

### Faster sensor settings

The tested Micro's USB interrupt endpoint has a 1 ms polling interval.
Both sensor settings read back as 1,600 Hz in the direct test, which
delivered about 1,000 USB reports/s. All 3,180 full-frame and 3,181
one-pixel reports in those measurement windows had both sensor fields.
The device did not deliver 1,600 separate samples/s to the driver.

With 1 ms event packets and immediate IMU delivery, single 7 s full-frame
ROS trials and separate one-pixel windows of about 5.6 s gave these results.

| Subscriber | Requested Hz | Delivered Hz | p99 gap | Max gap |
|---|---:|---:|---:|---:|
| In process | 800 | 807 | 2.02 ms | 4.88 ms |
| In process | 1,600 | 1,000 | 1.02 ms | 1.97 ms |
| Standalone | 800 | 807 | 2.02 ms | 2.27 ms |
| Standalone | 1,600 | 1,000 | 1.03 ms | 3.26 ms |
| Standalone, one pixel | 800 | 807 | 2.03 ms | 2.11 ms |
| Standalone, one pixel | 1,600 | 1,000 | 1.02 ms | 1.22 ms |

Across the entire crop sequence the faster setting still had one gap of
4.27 ms outside the one-pixel window. In-process CPU rose from 10.95% to
12.37% of one core in the full-frame trials. The [faster configuration](../../dv_ros2_capture/README.md#shorter-imu-report-intervals)
is optional. Verify its suitability for the estimator before using it.
