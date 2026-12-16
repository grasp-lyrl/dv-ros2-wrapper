#!/usr/bin/env python3
"""Check sensor timestamps in HDF5 exported by dv_ros2_bag_to_h5.py."""

import argparse

import h5py
import numpy as np

CHUNK = 1_000_000


def check_order(times):
    if not len(times):
        raise ValueError(f'Empty dataset {times.name}')
    # Include the preceding sample to check the boundary between chunks.
    for start in range(0, len(times), CHUNK):
        if np.any(np.diff(times[max(0, start - 1):start + CHUNK]) < 0):
            raise ValueError(f'Decreasing timestamps in {times.name}')


def compare(events, reference):
    t, other = events['t'], reference['t']
    check_order(other)
    # DDS discovery can start or stop the two topics on different packets.
    lo = max(t[0], other[0])
    hi = min(t[-1], other[-1])
    if lo > hi:
        raise ValueError('Reference and event streams do not overlap')

    from bisect import bisect_left, bisect_right
    a, b = bisect_left(t, lo), bisect_left(other, lo)
    count = bisect_right(t, hi) - a
    if not count or count != bisect_right(other, hi) - b:
        raise ValueError('Event counts differ or no events in shared interval')
    for start in range(0, count, CHUNK):
        end = min(start + CHUNK, count)
        for key in ('t', 'x', 'y', 'p'):
            if not np.array_equal(events[key][a + start:a + end], reference[key][b + start:b + end]):
                raise ValueError(f'Event mismatch in {key} within shared interval')
    print(f'{count} events match exactly within shared interval')


def check(events, imu, reference=None):
    t = events['t']
    samples = imu['t'][:]
    if len(t) < 2 or len(samples) < 2:
        raise ValueError('Need at least two events and two IMU samples')
    check_order(t)
    dt = np.diff(samples)
    print(f'{len(t)} events, {len(samples)} IMU samples')
    print(f'IMU repeated intervals {np.count_nonzero(dt == 0)}/{len(dt)}')
    print('IMU interval percentiles (min, p05, median, p95, max) in us',
          np.percentile(dt, [0, 5, 50, 95, 100]))
    if np.any(dt < 0):
        raise ValueError('Decreasing IMU timestamps')
    overlap = min(t[-1], samples[-1]) - max(t[0], samples[0])
    if overlap <= 0:
        raise ValueError('Event and IMU time ranges do not overlap')
    print(f'Clock overlap {overlap / 1e6:.6f} s')
    print('IMU minus event range endpoints (us)', samples[0] - t[0], samples[-1] - t[-1])
    if reference is not None:
        compare(events, reference)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file')
    parser.add_argument('--events', default='events')
    parser.add_argument('--imu', default='imu')
    parser.add_argument('--reference', help='Second events group to compare, e.g. legacy')
    args = parser.parse_args()
    with h5py.File(args.file, 'r') as data:
        check(data[args.events], data[args.imu], data[args.reference] if args.reference else None)


if __name__ == '__main__':
    main()
