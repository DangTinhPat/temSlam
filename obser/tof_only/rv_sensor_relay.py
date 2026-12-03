"""Relay timestamped ESP UART snapshots and VL53L8CX frames from the RV."""
import argparse
import os
import selectors
import socket
import time


def relay(client, tof, uart):
    with selectors.DefaultSelector() as sources:
        sources.register(tof, selectors.EVENT_READ, b'F2,')
        sources.register(uart, selectors.EVENT_READ, b'SENS ')
        pending = {tof: b'', uart: b''}
        while True:
            for key, _ in sources.select(timeout=2.0):
                src, prefix = key.fileobj, key.data
                data = src.recv(8192) if src is tof else os.read(uart, 8192)
                stamp_us = time.monotonic_ns() // 1000
                if not data:
                    if src is tof:
                        return
                    continue
                *lines, tail = (pending[src] + data).split(b'\n')
                pending[src] = tail if len(tail) <= 8192 else b''
                for line in lines:
                    if not line.startswith(prefix) or len(line) > 8192:
                        continue
                    if src == uart:
                        line = f'E1,{stamp_us},'.encode() + line
                    client.sendall(line.rstrip(b'\r') + b'\n')


def main():
    from rb1_hcr1_probe import serial_port

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', required=True)
    parser.add_argument('--port', type=int, default=8766)
    args = parser.parse_args()
    with socket.create_server((args.bind, args.port)) as listener:
        print(f'Relay listening on {args.bind}:{args.port}', flush=True)
        while True:
            client, _ = listener.accept()
            try:
                with client, socket.create_connection(('127.0.0.1', 9001), 3) as tof:
                    client.settimeout(1)
                    with serial_port('/dev/ttyS2') as uart:
                        relay(client, tof, uart)
            except OSError as exc:
                print(f'Sensor stream disconnected: {exc}', flush=True)


if __name__ == '__main__':
    main()
