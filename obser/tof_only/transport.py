"""Send timestamped TOFMAP records from an SBC to a PC over TCP."""
import argparse
import math
from pathlib import Path
import shutil
import socket
import subprocess
import sys

MAX_FRAME_BYTES = 8192
ROOT = Path(__file__).resolve().parents[2]


def relay(source, log, mapper):
    """Persist complete frames and forward them to the existing odometry mapper."""
    count, previous_time = 0, -1.
    while line := source.readline(MAX_FRAME_BYTES + 1):
        if len(line) > MAX_FRAME_BYTES or not line.endswith(b'\n'):
            raise ValueError(f'Frame {count + 1}: too long or missing newline')
        fields = line.split()
        if len(fields) != 77 or fields[0] != b'TOFMAP' or b'_' in line or not line.startswith(b'TOFMAP '):
            raise ValueError(f'Frame {count + 1}: expected TOFMAP with 76 numeric fields')
        fields = fields[1:]
        values = list(map(float, fields))
        stamp, _, _, _, _, _, _, ax, az, radius, track, head = values[:12]
        if (not all(map(math.isfinite, values)) or stamp < 0 or stamp <= previous_time
                or fields[1] not in (b'0', b'1') or not 0 < radius <= .2
                or not .05 < track <= 1. or abs(ax) > .5 or abs(az) > .5
                or abs(head) > .001 or any(not 0 <= r <= 4. for r in values[12:])):
            raise ValueError(f'Frame {count + 1}: invalid timestamp, geometry or ranges')
        log.write(line)
        mapper.write(line)
        mapper.flush()
        previous_time = stamp
        count += 1
    return count


def receive(host, port, session, calibration, executable):
    # Geometry for replay and RViz must describe the physical sensor, not the demo scene.
    from .geometry import tof_geometry

    tof_geometry(calibration)
    session = session.resolve()
    if session.exists():
        raise FileExistsError(session)
    if not executable.is_file():
        raise FileNotFoundError(f'Build rb_tof_mapper or pass --mapper. Missing {executable}')
    with socket.create_server((host, port)) as listener:
        print(f'Listening on {host}:{listener.getsockname()[1]}', flush=True)
        connection, _ = listener.accept()
        with connection, connection.makefile('rb') as source:
            connection.settimeout(10.)
            session.mkdir(parents=True)
            shutil.copyfile(calibration, session/'tof_geometry.xml')
            print(f'SESSION {session}', flush=True)
            with ((session/'sensors.log').open('wb', buffering=0) as log,
                  (session/'mapper.stderr').open('wb') as errors,
                  subprocess.Popen([executable.resolve(), session], stdin=subprocess.PIPE,
                                   stderr=errors) as mapper):
                try:
                    count = relay(source, log, mapper.stdin)
                finally:
                    mapper.stdin.close()
                if mapper.wait() != 0:
                    raise RuntimeError(f'Mapper failed. See {session / "mapper.stderr"}')
                if not count:
                    raise ValueError('Connection closed without sending any frames')
                print(f'Received {count} frames', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    sender = commands.add_parser('send', help='Read TOFMAP lines from stdin on the SBC')
    sender.add_argument('host', help='PC LAN address')
    sender.add_argument('--port', type=int, default=8765)
    receiver = commands.add_parser('receive', help='Record one connection on the PC')
    receiver.add_argument('session', type=Path, help='New output directory')
    receiver.add_argument('--bind', required=True, help='PC LAN address or 127.0.0.1 for testing')
    receiver.add_argument('--port', type=int, default=8765)
    receiver.add_argument('--calibration', required=True, type=Path, help='XML containing the measured tof_camera')
    receiver.add_argument('--mapper', type=Path, default=ROOT/'firmware/build/bin/rb_tof_mapper')
    args = parser.parse_args()
    try:
        if args.command == 'send':
            with socket.create_connection((args.host, args.port), timeout=10.) as connection:
                for line in sys.stdin.buffer:
                    connection.sendall(line)
        else:
            receive(args.bind, args.port, args.session, args.calibration, args.mapper)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
