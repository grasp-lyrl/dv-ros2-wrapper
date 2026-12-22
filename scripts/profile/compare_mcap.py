#!/usr/bin/env python3
"""Validate recorded sensors or compare warm-cache MCAP read and write costs."""

import argparse
from array import array
from bisect import bisect_right
from pathlib import Path
from statistics import median
import tempfile
import time

import rosbag2_py as bag


def open_reader(path):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id='mcap'), bag.ConverterOptions('', ''))
    return reader


def messages(reader):
    while reader.has_next():
        yield reader.read_next()


def read_topics(path, names):
    """Iterate selected topics from the start, including across split MCAP files."""
    reader = open_reader(path)
    reader.set_filter(bag.StorageFilter(topics=sorted(names)))
    yield from messages(reader)


def write(path, topics, data, config):
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(path), storage_id='mcap', storage_config_uri=config),
                bag.ConverterOptions('', ''))
    for topic in topics:
        writer.create_topic(topic)
    for packet in data:
        writer.write(*packet)
    writer.close()


def check_driver_status(topics, select, namespaces):
    """Reject recorded input faults even if the samples before a stall look valid."""
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from rclpy.serialization import deserialize_message

    names = {ns + '/diagnostics' for ns in namespaces}
    recorded = {topic.name for topic in topics
                if topic.type == 'diagnostic_msgs/msg/DiagnosticArray' and topic.name in names}
    if not recorded:
        return
    for _, payload, received in select(recorded):
        for status in deserialize_message(payload, DiagnosticArray).status:
            if not any(item.key == 'overwritten_packets' for item in status.values):
                continue  # Other diagnostic publishers can share this topic.
            if status.level != DiagnosticStatus.OK:
                raise ValueError(f'{status.hardware_id} {status.name} at {received} ns: {status.message}')


def check_sensors(select, namespace=''):
    """Validate one camera at a time, keeping independent clocks separate."""
    import numpy as np
    from dv_ros2_msgs.msg import PackedEvents
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu

    def micros(msg):
        stamp = msg.header.stamp
        if stamp.nanosec >= 1_000_000_000 or stamp.nanosec % 1000:
            raise ValueError('Invalid microsecond sensor timestamp')
        return stamp.sec * 1_000_000 + stamp.nanosec // 1000

    samples = array('q')
    events_topic, imu_topic = namespace + '/events', namespace + '/imu'
    frames = {events_topic: set(), imu_topic: set()}
    receipt_offsets = {events_topic: array('q'), imu_topic: array('q')}
    for topic, payload, received in select({imu_topic}):
        msg = deserialize_message(payload, Imu)
        frames[topic].add(msg.header.frame_id)
        a, w = msg.linear_acceleration, msg.angular_velocity
        if not np.isfinite([a.x, a.y, a.z, w.x, w.y, w.z]).all():
            raise ValueError('Non-finite IMU sample')
        samples.append(micros(msg))
        receipt_offsets[topic].append(received // 1000 - samples[-1])
    if len(samples) < 2:
        raise ValueError(f'Expected {events_topic} and at least two {imu_topic} samples')
    imu = np.asarray(samples, dtype=np.int64)
    dt = np.diff(imu)
    if np.any(dt < 0):
        raise ValueError(f'Decreasing sensor timestamps on {imu_topic}')

    # Keep only one decoded packet in memory. At high rates a pair of cameras
    # can produce over 100 MB of 64-bit event timestamps per second.
    first = last = None
    count = matches = checked = 0
    for topic, payload, received in select({events_topic}):
        msg = deserialize_message(payload, PackedEvents)
        frames[topic].add(msg.header.frame_id)
        words = np.asarray(msg.words, dtype=np.uint32)
        if not len(words) or words[0] >> 21:
            raise ValueError('Each packet must start with a zero delta')
        if not (0 < msg.width <= 1024 and 0 < msg.height <= 1024):
            raise ValueError('Invalid packed sensor dimensions')
        if (words & 1023).max() >= msg.width or ((words >> 10) & 1023).max() >= msg.height:
            raise ValueError('Event outside sensor bounds')
        start = micros(msg)
        if last is not None and start < last:
            raise ValueError(f'Decreasing sensor timestamps on {topic}')
        if first is None:
            first = start
        events = start + np.cumsum(words >> 21, dtype=np.int64)
        last = int(events[-1])
        receipt_offsets[topic].append(received // 1000 - last)
        count += len(words)
        # Consume each IMU sample once, even if adjacent packets share a timestamp.
        end = bisect_right(samples, last, lo=checked)
        candidates = imu[checked:end]
        matches += np.count_nonzero(events[np.searchsorted(events, candidates)] == candidates)
        checked = end
    if first is None:
        raise ValueError(f'No packets on {events_topic}')
    for topic, names in frames.items():
        if len(names) != 1:
            raise ValueError(f'Frame ID changed on {topic}: {names}')
        print(f'{topic} frame {next(iter(names))!r}')
        offsets = np.percentile(receipt_offsets[topic], [50, 99, 100])
        print(f'{topic} bag receipt minus last sensor stamp p50, p99, max in us', offsets.round(1))
    overlap = checked - np.searchsorted(imu, first)
    if not overlap:
        raise ValueError('No IMU samples within the event time range')
    print(f'{count} events, {len(imu)} IMU samples, {np.count_nonzero(dt == 0)} repeated IMU intervals')
    print('IMU interval p05, median, p95 in us', np.percentile(dt, [5, 50, 95]))
    print(f'{matches}/{overlap} IMU timestamps in the overlap coincide with an event timestamp')
    return frames[events_topic] | frames[imu_topic]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='MCAP bag directory (benchmarks load the full bag into RAM)')
    parser.add_argument('--repeats', type=int, default=5)
    parser.add_argument('--check-sensors', action='store_true',
                        help='validate each packed events topic and its namespaced IMU')
    parser.add_argument('--check-only', action='store_true',
                        help='stream sensor and diagnostic checks without caching or rewriting the bag')
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('--repeats must be positive')
    reader = open_reader(args.input)
    topics = reader.get_all_topics_and_types()
    data = None if args.check_only else list(messages(reader))
    del reader

    def select(names):
        if data is None:
            return read_topics(args.input, names)
        return (packet for packet in data if packet[0] in names)

    if args.check_sensors or args.check_only:
        namespaces = sorted(topic.name[:-len('/events')] for topic in topics
                            if topic.name.endswith('/events') and topic.type == 'dv_ros2_msgs/msg/PackedEvents')
        if not namespaces:
            raise ValueError('No packed events topics found')
        check_driver_status(topics, select, namespaces)
        seen = set()
        for namespace in namespaces:
            frames = check_sensors(select, namespace)
            if len(namespaces) > 1 and ('' in frames or frames & seen):
                raise ValueError(f'Missing or shared camera frame ID in {namespace}: {frames}')
            seen.update(frames)
        if args.check_only:
            return
    config = Path(__file__).resolve().parents[2] / 'dv_ros2_capture/config'
    configs = {'default': '', 'zstd': str(config / 'mcap_zstd.yaml'),
               'zstd_default': str(config / 'mcap_zstd_default.yaml')}
    results = {name: [] for name in configs}
    print(f'{len(data)} messages, {sum(len(packet[1]) for packet in data)} CDR bytes')
    order = list(configs)
    for _ in range(args.repeats):
        for name in order:
            with tempfile.TemporaryDirectory() as folder:
                path = Path(folder) / 'bag'
                start = time.process_time_ns()
                write(path, topics, data, configs[name])
                written = time.process_time_ns()
                replay = list(messages(open_reader(path)))
                stop = time.process_time_ns()
                if replay != data:
                    raise ValueError(f'{name} changed CDR data, ordering or receive times')
                del replay
                size = sum(p.stat().st_size for p in path.glob('*.mcap'))
                results[name].append((size, (written - start) / 1e6, (stop - written) / 1e6))
        order.reverse()
    print('format,bytes,write_cpu_ms,read_cpu_ms')
    for name, trials in results.items():
        print(name, *(median(values) for values in zip(*trials)), sep=',')


if __name__ == '__main__':
    main()
