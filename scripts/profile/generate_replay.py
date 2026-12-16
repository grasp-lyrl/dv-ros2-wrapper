"""Generate event-only AEDAT4 load tests. Each packet represents one millisecond."""

import argparse
from pathlib import Path

import dv_processing as dv


def generate(path, count, duration_ms):
    if path.exists():
        raise FileExistsError(path)
    resolution = (640, 480)
    config = dv.io.MonoCameraWriter.EventOnlyConfig('Profile', resolution, dv.CompressionType.NONE)
    writer = dv.io.MonoCameraWriter(str(path), config)
    for k in range(duration_ms):
        # Equal sensor timestamps within a packet, random x/y, no real IMU or USB.
        events = dv.data.generate.uniformlyDistributedEvents(
            1_700_000_000_000_000 + 1000 * k, resolution, count, k)
        writer.writeEventPacket(events.toPacket())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--count', type=int, required=True, help='events per 1 ms packet')
    parser.add_argument('--duration-ms', type=int, default=6500)
    args = parser.parse_args()
    generate(args.file, args.count, args.duration_ms)
