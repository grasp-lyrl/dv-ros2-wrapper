#!/usr/bin/env python3
"""Compare steady-state capture, transport and recorder CPU on a live camera."""

import argparse
import collections
import json
import re
from pathlib import Path
import signal
import subprocess
import time

import numpy as np

MODES = ('idle', 'intra', 'events', 'imu', 'estimate', 'dds', 'standalone', 'record', 'zstd')


def snapshot(pid):
    base = Path('/proc') / str(pid)
    threads = {}
    for task in (base / 'task').iterdir():
        try:
            name = 'main' if task.name == str(pid) else (task / 'comm').read_text().strip()
            runtime, _, switches = map(int, (task / 'schedstat').read_text().split())
            threads[task.name] = name, runtime, switches
        except FileNotFoundError:
            pass
    rss = next(line for line in (base / 'status').read_text().splitlines() if line.startswith('VmRSS:'))
    return threads, int(rss.split()[1]) / 1024


def usage(before, after, seconds):
    cpu = collections.Counter()
    switches = 0
    for tid, (name, runtime, runs) in after[0].items():
        _, initial, count = before[0].get(tid, ('', 0, 0))
        cpu[name] += (runtime - initial) / (seconds * 1e7)
        switches += runs - count
    return dict(cpu_pct=sum(cpu.values()), runs_s=switches / seconds,
                rss_mib=after[1], thread_pct=dict(cpu))


def summarize(path, start, stop):
    data = np.atleast_1d(np.genfromtxt(path, delimiter=',', names=True, dtype=np.int64))
    rows = data[(data['arrival'] >= start) & (data['arrival'] < stop)]
    duration = (stop - start) / 1e6
    result = {}
    # Retain startup anomalies that a steady-state CPU window would hide.
    # A separate subscriber can miss startup entirely during DDS discovery.
    startup = data[(data['arrival'] < start) & (data['imu'] == 1)]['first']
    if len(startup):
        dt = np.diff(startup)
        result['warmup_imu'] = dict(samples=len(startup), repeated=int(np.count_nonzero(dt == 0)),
                                    regressions=int(np.count_nonzero(dt < 0)))
    for name, stream in [('events', rows[rows['imu'] == 0]), ('imu', rows[rows['imu'] == 1])]:
        if not len(stream):
            continue
        # Camera clock offsets can vary across sessions. Keep absolute
        # apparent age separate from the elapsed DDS-to-callback interval.
        first, last = stream['first'], stream['last']
        dt = first[1:] - last[:-1]
        delivered = stream['source'] > 0
        metrics = dict(rate_hz=stream['count'].sum() / duration, packets_s=len(stream) / duration,
                       per_packet=stream['count'].mean(), regressions=int(sum(dt < 0)),
                       repeated=int(sum(dt == 0)), intervals=len(dt),
                       ahead_of_host=int(sum(last > stream['arrival'])))
        series = {'age_first': stream['arrival'] - first, 'age_last': stream['arrival'] - last,
                  'packet_span': last - first, 'callback_gap': np.diff(stream['arrival']),
                  'dds': (stream['arrival'] - stream['source'])[delivered]}
        if name == 'imu' and len(dt):
            metrics['interval_std_us'] = float(np.std(dt))
            series['interval'] = dt
            gaps = series['callback_gap']
            metrics['callback_gap_p999_us'] = float(np.percentile(gaps, 99.9))
            metrics['callback_gaps_over_4ms'] = int(np.count_nonzero(gaps > 4000))
        for key, values in series.items():
            if len(values):
                metrics[key + '_us'] = np.percentile(values, [0, 50, 95, 99, 100]).tolist()
        result[name] = metrics
    return result


def measure(args, run, mode, period):
    folder = args.out / f'{run:02d}-{mode}-{period}'
    folder.mkdir()
    processes = {}
    samples = folder / 'samples.csv'
    library = args.prefix / 'lib/libcapture_node_component.so'
    config = args.prefix / 'share/dv_ros2_capture/config/settings.yaml'
    params = ['--ros-args', '--params-file', str(config), '-p', f'timeIncrement:={period}']
    if args.mipi_timeout_us is not None:
        params.extend(['-p', f'mipiTimeoutUs:={args.mipi_timeout_us}'])
    if args.queue_notifications:
        params.extend(['-p', 'useQueueNotifications:=true'])
    if args.low_latency_imu is not None:
        params.extend(['-p', f'lowLatencyImu:={str(args.low_latency_imu).lower()}'])
    if args.imu_rate_hz is not None:
        for sensor in ('Accel', 'Gyro'):
            params.extend(['-p', f'imu{sensor}DataRate:={args.imu_rate_hz}Hz'])
    if args.aedat4:
        params.extend(['-p', f'aedat4FilePath:={args.aedat4.resolve()}', '-p', 'imu:=false'])
    if mode == 'estimate':
        params.extend(['-p', 'estimateRepeatedImuTimes:=true'])

    def start(key, cmd, ready):
        log = folder / (key + '.log')
        with log.open('w') as out:
            proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT)
        processes[key] = proc
        deadline = time.monotonic() + 15
        while ready not in log.read_text(errors='replace'):
            if time.monotonic() > deadline or proc.poll() is not None:
                raise RuntimeError(f'{key} failed to start, see {log}')
            time.sleep(.05)

    try:
        if mode == 'standalone':
            start('driver', [args.standalone or args.prefix / 'lib/dv_ros2_capture/capture_node', *params],
                  'Spinning eventsPublisher')
        else:
            sub = {'events': 'events', 'imu': 'imu', 'intra': 'both', 'estimate': 'both'}.get(mode, 'none')
            output = folder / 'driver.csv' if sub == 'none' else samples
            start('driver', [args.probe, library, sub, output, *params], 'READY')
        if mode in ('dds', 'standalone'):
            start('subscriber', [args.probe, '-', 'both', samples], 'READY')
        if mode in ('record', 'zstd'):
            extra = ['--storage-config-file', config.with_name('mcap_zstd.yaml')] if mode == 'zstd' else []
            if args.qos:
                extra.extend(['--qos-profile-overrides-path', args.qos])
            start('recorder', ['ros2', 'bag', 'record', '-s', 'mcap', '-o', folder / 'bag',
                               *extra, '--topics', '/events', '/imu'], 'All requested topics are subscribed')
        time.sleep(args.warmup)
        initial = {k: snapshot(p.pid) for k, p in processes.items()}
        if args.usb_urbnum:
            urbs = int(args.usb_urbnum.read_text())
        t0, start_us = time.monotonic(), time.time_ns() // 1000
        time.sleep(args.seconds)
        seconds, stop_us = time.monotonic() - t0, time.time_ns() // 1000
        if args.usb_urbnum:
            urbs = int(args.usb_urbnum.read_text()) - urbs
        final = {k: snapshot(p.pid) for k, p in processes.items()}
    finally:
        for p in reversed(list(processes.values())):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()

    result = dict(run=run, mode=mode, period_us=period, seconds=seconds, start_us=start_us, stop_us=stop_us)
    if args.usb_urbnum:
        result['usb_requests_s'] = urbs / seconds
    log = (folder / 'driver.log').read_text()
    verified = re.search(r'MIPI timeout verified at (\d+) us', log)
    if verified:
        result['mipi_timeout_us'] = int(verified.group(1))
        if 'IMU uses USB report times mapped to the camera clock' in log:
            result['imu_time_source'] = 'usb_report'
        elif 'Estimating repeated IMU times' in log:
            result['imu_time_source'] = 'interpolated'
        else:
            result['imu_time_source'] = 'event_frame'
    result['queue_notifications'] = 'Using live camera queue notifications' in log
    result['low_latency_imu'] = 'Immediate Micro IMU delivery enabled' in log
    if args.low_latency_imu is not None and result['low_latency_imu'] != args.low_latency_imu:
        raise RuntimeError(f'IMU delivery mode not verified, see {folder}/driver.log')
    if args.imu_rate_hz is not None:
        for sensor in ('Accel', 'Gyro'):
            if not re.search(rf'imu{sensor}DataRate:\s*{args.imu_rate_hz}Hz\b', log):
                raise RuntimeError(f'IMU {sensor} rate override missing, see {folder}/driver.log')
        result['requested_imu_rate_hz'] = args.imu_rate_hz
    if args.queue_notifications and not result['queue_notifications']:
        raise RuntimeError(f'Queue notifications not active, see {folder}/driver.log')
    if args.mipi_timeout_us is not None and result.get('mipi_timeout_us') != args.mipi_timeout_us:
        raise RuntimeError(f'MIPI override not verified, see {folder}/driver.log')
    for key, proc in processes.items():
        if proc.returncode != 0:
            raise RuntimeError(f'{key} exit {proc.returncode}, see {folder}')
        result[key] = usage(initial[key], final[key], seconds)
    if mode in ('record', 'zstd'):
        import yaml
        result['transport_loss_reports'] = [int(n) for n in re.findall(
            r'Number of messages lost on the transport layer: (\d+)', (folder / 'recorder.log').read_text())]
        if result['transport_loss_reports']:
            print(f'WARNING: check {folder}/recorder.log for lost messages', flush=True)
        info = yaml.safe_load((folder / 'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
        duration = info['duration']['nanoseconds'] * 1e-9
        if duration <= 0:
            raise RuntimeError(f'Recorder produced no timed data, see {folder}/recorder.log')
        result['bag_bytes_s'] = sum(p.stat().st_size for p in (folder / 'bag').glob('*.mcap')) / duration
        result['bag_packets_s'] = {t['topic_metadata']['name']: t['message_count'] / duration
                                    for t in info['topics_with_message_count']}
    elif mode != 'idle':
        result.update(summarize(samples, start_us, stop_us))
        for name in ('events', 'imu'):
            if args.aedat4 and name == 'imu':
                continue
            if mode in (name, 'intra', 'estimate', 'dds', 'standalone') and name not in result:
                raise RuntimeError(f'No {name} received in {folder}')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--probe', type=Path, required=True)
    parser.add_argument('--standalone', type=Path, help='alternate executable for standalone mode')
    parser.add_argument('--aedat4', type=Path, help='event-only replay file, instead of a live camera')
    parser.add_argument('--qos', type=Path, help='optional rosbag2 QoS overrides YAML')
    parser.add_argument('--mipi-timeout-us', type=int, help='override the live DVXplorerM sensor timeout')
    parser.add_argument('--queue-notifications', action='store_true', help='wake on queued live packets')
    parser.add_argument('--low-latency-imu', action=argparse.BooleanOptionalAction,
                        help='override immediate IMU delivery on a live Micro')
    parser.add_argument('--imu-rate-hz', type=int, choices=(25, 50, 100, 200, 400, 800, 1600),
                        help='request the same rate for the live accelerometer and gyroscope')
    parser.add_argument('--usb-urbnum', type=Path, help='camera sysfs urbnum file for USB request counts')
    parser.add_argument('--periods', nargs='+', type=int, default=[1000, 2000, 4000])
    parser.add_argument('--modes', choices=MODES, nargs='+', default=['idle', 'intra', 'dds'])
    parser.add_argument('--seconds', type=float, default=5)
    parser.add_argument('--warmup', type=float, default=1.5)
    parser.add_argument('--repeats', type=int, default=2)
    args = parser.parse_args()
    if args.mipi_timeout_us is not None and args.mipi_timeout_us <= 0:
        parser.error('MIPI timeout must be positive')
    if args.aedat4 and (args.mipi_timeout_us is not None or args.usb_urbnum or args.queue_notifications
                       or args.low_latency_imu is not None or args.imu_rate_hz is not None):
        parser.error('USB, MIPI and delivery mode overrides require a live camera')
    if min(args.periods) <= 0 or min(args.seconds, args.repeats) <= 0 or args.warmup < 0:
        parser.error('periods, seconds and repeats must be positive, warmup nonnegative')
    if args.aedat4 and set(args.modes).intersection({'record', 'zstd', 'imu', 'estimate'}):
        parser.error('event-only replay requires idle, events, intra, dds or standalone modes')
    for path in (args.probe, args.aedat4, args.qos, args.standalone, args.usb_urbnum):
        if path is not None and not path.is_file():
            parser.error(f'file does not exist: {path}')
    # Popen searches PATH for a bare filename, even when launched from its directory.
    args.probe = args.probe.resolve()
    if args.standalone:
        args.standalone = args.standalone.resolve()
    args.prefix = Path(subprocess.check_output(['ros2', 'pkg', 'prefix', 'dv_ros2_capture'], text=True).strip())
    args.out.mkdir(parents=True)
    cases = [(mode, period) for period in args.periods for mode in args.modes]
    with (args.out / 'results.jsonl').open('w') as output:
        for run in range(1, args.repeats + 1):
            for mode, period in cases:
                result = measure(args, run, mode, period)
                print(json.dumps(result), file=output, flush=True)
                total = sum(result[k]['cpu_pct'] for k in ('driver', 'subscriber', 'recorder') if k in result)
                print(f'{run} {mode:10} {period:5} us  total CPU {total:.2f}% of one core', flush=True)
            cases.reverse()


if __name__ == '__main__':
    main()
