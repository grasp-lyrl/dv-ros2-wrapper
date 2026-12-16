#!/usr/bin/env python3
"""Measure warm-cache MCAP read and write costs for the same CDR messages."""

import argparse
from pathlib import Path
from statistics import median
import tempfile
import time

import rosbag2_py as bag


def read(path):
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id='mcap'), bag.ConverterOptions('', ''))
    topics = reader.get_all_topics_and_types()
    data = []
    while reader.has_next():
        data.append(reader.read_next())
    return topics, data


def write(path, topics, data, config):
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(path), storage_id='mcap', storage_config_uri=config),
                bag.ConverterOptions('', ''))
    for topic in topics:
        writer.create_topic(topic)
    for packet in data:
        writer.write(*packet)
    writer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='short MCAP bag directory (loaded into RAM)')
    parser.add_argument('--repeats', type=int, default=5)
    args = parser.parse_args()
    topics, data = read(args.input)
    configs = {'default': '', 'zstd': str(Path(__file__).resolve().with_name('zstd.yaml'))}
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
                _, replay = read(path)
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
