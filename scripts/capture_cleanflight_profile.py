#!/usr/bin/env python3
"""Read-only Cleanflight identity/configuration inventory; never authorizes output.

Run with propellers removed and the flight application stopped. The resulting
draft requires measured control/IMU/navigation values and commissioning evidence.
No firmware settings are changed and MSP_SET_RAW_RC is never transmitted.
"""
import argparse
import json
import os
from pathlib import Path
import select
import stat
import termios
import time

COMMANDS = (1, 2, 3, 4, 32, 34, 36, 44, 59, 64, 75, 77, 111, 114, 119, 125, 131, 160)


def query(fd, command):
    if command not in COMMANDS:
        raise ValueError('read-only inventory command required')
    termios.tcflush(fd, termios.TCIFLUSH)
    os.write(fd, b'$M<'+bytes((0, command, command)))
    data = bytearray()
    deadline = time.monotonic()+.5
    while time.monotonic() < deadline:
        readable, _, _ = select.select([fd], [], [], max(0., deadline-time.monotonic()))
        if not readable:
            break
        data.extend(os.read(fd, 1024))
        while len(data) >= 6:
            if data[:3] not in (b'$M>', b'$M!'):
                del data[0]
                continue
            length, reply = data[3:5]
            if len(data) < length+6:
                break
            frame = bytes(data[:length+6])
            del data[:length+6]
            checksum = 0
            for value in frame[3:]:
                checksum ^= value
            if checksum == 0 and reply == command:
                if frame[2] == ord('!'):
                    raise ValueError(f'firmware rejects MSP {command}; unsupported profile')
                return frame[5:-1].hex()
    raise TimeoutError(f'MSP {command} inventory timed out; no write commands sent')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', required=True)
    parser.add_argument('--baud', type=int, choices=(57600, 115200), required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    device = Path(args.device)
    if str(device.parent) not in ('/dev/serial/by-id', '/dev/serial/by-path') or 'UNCONFIGURED' in str(device):
        parser.error('persistent serial identity required')
    original = device.stat()
    if not stat.S_ISCHR(original.st_mode):
        parser.error('serial identity must resolve to a character device')
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
    try:
        opened = os.fstat(fd)
        if not stat.S_ISCHR(opened.st_mode) or opened.st_rdev != original.st_rdev:
            raise ValueError('device changed while opening inventory')
        import tty
        tty.setraw(fd)
        settings = termios.tcgetattr(fd)
        settings[4] = settings[5] = getattr(termios, f'B{args.baud}')
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        packets, unavailable = {}, {}
        for command in COMMANDS:
            try:
                packets[str(command)] = query(fd, command)
            except (ValueError, TimeoutError) as error:
                # Inventory remains useful on firmware with deprecated queries.
                # Missing packets never become accepted commissioning evidence.
                unavailable[str(command)] = str(error)
    finally:
        os.close(fd)
    draft = dict(schema=1, firmware_family='Cleanflight', controller_board='SPRACINGF3_ACRO',
                 simulated=False, serial_identity=str(device),
                 inventory=dict(major=os.major(original.st_rdev), minor=os.minor(original.st_rdev),
                                captured_unix=time.time(), actuator_commands_sent=False),
                 expected_packets=packets, unavailable_packets=unavailable,
                 evidence={}, control={}, imu={}, navigation={})
    with args.output.open('x') as output:
        json.dump(draft, output, indent=2)
    print(f'Read-only inventory saved to {args.output}; draft is intentionally not flight-ready')
    if unavailable:
        print('Unsupported/unavailable queries: '+', '.join(unavailable))


if __name__ == '__main__':
    main()
