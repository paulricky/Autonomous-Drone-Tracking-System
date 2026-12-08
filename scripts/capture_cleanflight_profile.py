#!/usr/bin/env python3
"""Read-only Cleanflight identity/configuration inventory; never authorizes output.

Run with propellers removed and the flight application stopped. The resulting
draft requires mode-appropriate configuration and actual bench evidence.
No firmware settings are changed and MSP_SET_RAW_RC is never transmitted.
"""
import argparse
import fcntl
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


def manual_receiver_configuration(packets):
    """Derive receiver/AUX values from read-only inventory; never invent test evidence."""
    mapping = list(bytes.fromhex(packets['64']))
    rx = bytes.fromhex(packets['44'])
    ranges = bytes.fromhex(packets['34'])
    if len(mapping) != 8 or sorted(mapping) != list(range(8)) or len(rx) < 7 or len(ranges) % 4:
        raise ValueError('Complete RX_MAP, RX_CONFIG and AUX ranges required')
    midpoint = int.from_bytes(rx[3:5], 'little')
    mincheck = int.from_bytes(rx[5:7], 'little')
    if not 1400 <= midpoint <= 1600 or not 1000 < mincheck < midpoint:
        raise ValueError('Verify receiver midpoint and mincheck before manual operation')
    active = [tuple(ranges[i:i+4]) for i in range(0, len(ranges), 4) if ranges[i+2] < ranges[i+3]]
    def activation(mode):
        entries = [entry for entry in active if entry[0] == mode]
        if len(entries) != 1 or entries[0][1] > 3:
            raise ValueError('Configure exactly one distinct AUX range each for ARM and ANGLE, then recapture inventory')
        _, aux, low, high = entries[0]
        return aux+4, 900+25*((low+high)//2)
    arm_aux, arm_on = activation(0)
    angle_aux, angle_on = activation(1)
    if arm_aux == angle_aux:
        raise ValueError('ARM and ANGLE must use distinct AUX channels')
    neutral = [midpoint, midpoint, midpoint, 1000, 1000, 1000, 1000, 1000]
    for aux in range(4, 8):
        safe = next((value for value in (1000, 1500, 2000, 900, 2100)
                     if all(not (900+25*lo <= value < 900+25*hi)
                            for _, channel, lo, hi in active if channel+4 == aux)), None)
        if safe is None:
            raise ValueError('No inactive AUX value; correct mode ranges and recapture')
        neutral[aux] = safe
    neutral[angle_aux] = angle_on
    return dict(channel_map=mapping, neutral=neutral, arm_aux=arm_aux, angle_aux=angle_aux,
                arm_on=arm_on, arm_off=neutral[arm_aux], angle_on=angle_on,
                idle_throttle=1000, feedback_max_age=.2, command_max_age=.2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('autonomous', 'manual_stabilized'), default='autonomous')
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
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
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
    if args.mode == 'manual_stabilized':
        draft['control'] = manual_receiver_configuration(packets)
        draft['not_applicable'] = ['localization', 'stereo', 'ground_detector', 'thrust_table', 'imu_conversion', 'navigation']
    with args.output.open('x') as output:
        json.dump(draft, output, indent=2)
    print(f'Read-only inventory saved to {args.output}; complete actual receiver/ANGLE/ARM/failsafe bench evidence before enabling output')
    if unavailable:
        print('Unsupported/unavailable queries: '+', '.join(unavailable))


if __name__ == '__main__':
    main()
