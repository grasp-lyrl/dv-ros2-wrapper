# DVXplorer Micro profile on Jetson Orin NX

The original 49 trials below used the 2,000 µs sensor timeout. For the
250 µs driver default, see the [MIPI comparison](#mipi-timeout-follow-up),
[parser measurements](#dv-processing-camera-readout) and
[USB transfer optimization](#usb-transfer-optimization).

**Keep the capture component and live consumers together.** Then
try a 2 ms packet interval for mixed live use, and use MCAP chunk compression
for recording. For the standalone executable, replace repeated executor creation.
No production parameters or driver code were changed by this profiling pass.

[49 individual trials](trials_orin.csv) · [Codec timings](codec_orin.csv) · [Reproduction instructions](README.md)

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
that capture stopped. Test disconnect and AEDAT4 EOF before adopting it.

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

A further experiment would separate the host poll period from sensor packet
duration. At 1 ms the in-process run used about 4,479 scheduler dispatches/s.
At 4 ms it used 2,228. A notification from the camera reader could avoid
empty polls while keeping a short packet duration. Measure tail latency and
buffer overflow before changing the reader.

## Recording size, speed and integrity

Rewriting the **same** 9,968 messages (5.512 s, 405,996 events, 4,452 IMU
samples) gave these median results over seven trials with rosbag2_py.
Times are CPU milliseconds for the entire short bag including Python overhead.

| Storage | MCAP bytes | Write CPU | Read CPU |
|---|---:|---:|---:|
| Default | 3,747,342 | 22.13 ms | 28.76 ms |
| [Zstd Fastest, 1 MiB chunks](zstd.yaml) | 1,909,249 | 29.92 ms | 32.51 ms |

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
- **IMU timestamps still repeat upstream.** 33,623 of 48,425 adjacent raw IMU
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
The IMU still uses the last event parser timestamp.
