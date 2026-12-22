#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Exercise the STS driver over loopback with a disarmed Plane SITL and two simulated servos."""

import argparse
import math
import socket
import struct
import subprocess
import tempfile
import time
from contextlib import closing
from pathlib import Path

from pymavlink import DFReader, mavutil

DEFAULT_BINARY = Path(__file__).resolve().parents[3] / 'build/sitl/bin/arduplane'
# Use fixed trim/max outputs and asymmetric ranges so the expected mapping is independent of RC inputs.
DEFAULTS = """SERIAL2_PROTOCOL 52
SERIAL2_BAUD 1000
LOG_DISARMED 1
SCHED_LOOP_RATE 50
FTS_GCS_HZ 5
SERVO7_FUNCTION 135
SERVO7_TRIM 1432
SERVO8_FUNCTION 136
SERVO8_MAX 1940
FTS_1_ID 1
FTS_1_CH 7
FTS_1_MIN 1700
FTS_1_TRIM 2048
FTS_1_MAX 2400
FTS_2_ID 2
FTS_2_CH 8
FTS_2_MIN 1530
FTS_2_TRIM 2000
FTS_2_MAX 2310
"""
DEG_PER_COUNT = 360 / 4096
# At 50 Hz, alternating two IDs means 50 missing replies span two simulated seconds.
DROP_START = 51
DROP_END = DROP_START + 50


def frame(body):
    return b'\xff\xff' + body + bytes([~sum(body) & 0xFF])


def reply(bus, request, count):
    servo_id = request[2]
    if servo_id == 1:
        # Warm up the logger before the short burst of 15 missing or invalid samples.
        count -= 20
        # Faulty responses use a distinct position that must never appear in CSRV.
        if 4 <= count <= 6:
            return
        if 7 <= count <= 9:
            bad = frame(struct.pack('<BBBH', 1, 4, 0, 2200))
            bus.sendall(bad[:-1] + bytes([bad[-1] ^ 1]))
            return
        if 10 <= count <= 12:
            bus.sendall(frame(struct.pack('<BBBH', 2, 4, 0, 2200)))
            return
        if 13 <= count <= 15:
            bus.sendall(frame(struct.pack('<BBBH', 1, 4, 1, 2200)))
            return
        if 16 <= count <= 18:
            bus.sendall(frame(struct.pack('<BBBH', 1, 4, 0, 0x1001)))
            return

    position = 2176 if servo_id == 1 else 1904
    response = frame(struct.pack('<BBBH', servo_id, 4, 0, position))
    if servo_id == 1:
        # Exercise resynchronisation after line noise and a local request echo.
        bus.sendall(b'\x73' + request + response[:3])
        time.sleep(0.001)
        bus.sendall(response[3:])
    else:
        bus.sendall(response)


def check_mavlink(gcs, received):
    expected = {'FTS1_DEG': 128 * DEG_PER_COUNT, 'FTS2_DEG': -96 * DEG_PER_COUNT}
    while True:
        msg = gcs.recv_match(type='NAMED_VALUE_FLOAT')
        if msg is None:
            return
        if msg.name in expected:
            if not math.isclose(msg.value, expected[msg.name], abs_tol=0.001):
                raise AssertionError(f'Incorrect live position: {msg}')
            received.add(msg.name)


def exercise(bus, mode, gcs, notices):
    received = set()
    reads = {1: 0, 2: 0}
    writes = 0
    dropout_writes = 0
    startup_polls = {6: 0, 7: 0}
    write_seen = False
    expected_write = frame(bytes.fromhex('FE 0A 83 2A 02 01 00 08 02 06 09'))
    bus.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    bus.settimeout(8)
    start = time.monotonic()
    with bus.makefile('rb') as stream:
        while time.monotonic() - start < 15:
            header = stream.read(4)
            if len(header) != 4 or header[:2] != b'\xff\xff':
                raise AssertionError(f'Unexpected header or EOF: {header.hex()}')
            packet = header + stream.read(header[3])
            if packet == expected_write:
                if mode != 2:
                    raise AssertionError('Read-only mode sent a position command')
                writes += 1
                if DROP_START <= reads[1] < DROP_END:
                    dropout_writes += 1
                write_seen = True
            else:
                servo_id = packet[2]
                if servo_id not in reads or packet != frame(bytes([servo_id, 4, 2, 0x38, 2])):
                    raise AssertionError(f'Unexpected STS packet: {packet.hex(" ")}')
                if mode == 2 and not write_seen:
                    if writes:
                        raise AssertionError('Control stopped while polling for feedback')
                    startup_polls[servo_id + 5] += 1
                write_seen = False
                reads[servo_id] += 1
                if mode == 2 and servo_id == 1 and reads[1] == DROP_END:
                    received.discard('FTS1_DEG')
                if mode != 2 or servo_id != 1 or not DROP_START <= reads[1] < DROP_END:
                    reply(bus, packet, reads[servo_id])

            check_mavlink(gcs, received)
            if notices and (mode == 1 or reads[1] < DROP_START + 20):
                raise AssertionError(f'False warning on short loss: {notices}')
            if reads[1] < DROP_END and len(notices) > 1:
                raise AssertionError(f'Repeated warning or premature recovery: {notices}')
            # Keep polling after recovery so live telemetry and log records can arrive.
            if min(reads.values()) >= (DROP_END + 35 if mode == 2 else 75):
                break
        else:
            raise AssertionError(f'Polling stalled: {reads}, writes={writes}')
    if len(received) != 2:
        raise AssertionError(f'Missing MAVLink feedback, only received {received}')
    if mode == 2:
        if dropout_writes < 75:
            raise AssertionError(f'Too few sync writes during feedback loss: {dropout_writes}')
        expected = [(mavutil.mavlink.MAV_SEVERITY_WARNING, 'FTS unhealthy: ID 1 no feedback'),
                    (mavutil.mavlink.MAV_SEVERITY_INFO, 'FTS healthy')]
        if notices != expected:
            raise AssertionError(f'Unexpected loss/recovery messages: {notices}')
        print(f'ID 1 dropout: {dropout_writes} sync writes, warning and recovery OK')
    return reads, writes, startup_polls


def check_log(directory, mode, startup_polls):
    files = list((directory / 'logs').glob('*.BIN'))
    if not files:
        raise AssertionError('SITL produced no DataFlash log')
    log = DFReader.DFReader_binary(str(max(files, key=lambda f: f.stat().st_size)))
    # CSRV IDs are zero-based SRV channel indices, unrelated to the STS IDs.
    measured = {6: 128 * DEG_PER_COUNT, 7: -96 * DEG_PER_COUNT}
    commanded = {6: 0, 7: 310 * DEG_PER_COUNT}
    samples = {6: 0, 7: 0}
    last_id1_us = None
    longest_gap_us = 0
    missing_samples = 0
    missing_in_longest_gap = 0
    while True:
        row = log.recv_match(type=['CSRV', 'MSG'])
        if row is None:
            break
        if row.get_type() == 'MSG':
            if row.Message.startswith(('FTS unhealthy', 'FTS healthy')):
                raise AssertionError(f'Ground-station notice leaked to DataFlash: {row}')
            continue
        if row.Id not in measured:
            raise AssertionError(f'Unexpected telemetry channel: {row}')
        missing = math.isnan(row.Pos)
        if not missing and not math.isclose(row.Pos, measured[row.Id], abs_tol=0.001):
            raise AssertionError(f'Incorrect feedback or invalid packet accepted: {row}')
        if mode == 1 and missing:
            raise AssertionError(f'Read-only mode logged a missing reply: {row}')
        if mode == 1 and not math.isnan(row.PosCmd):
            raise AssertionError(f'Read-only mode reported a command: {row}')
        # Startup may poll positions before the first valid PWM outputs are available.
        if mode == 2 and math.isnan(row.PosCmd) and not any(samples.values()) and startup_polls[row.Id] > 0:
            startup_polls[row.Id] -= 1
            continue
        if mode == 2 and not math.isclose(row.PosCmd, commanded[row.Id], abs_tol=0.001):
            raise AssertionError(f'Incorrect commanded angle: {row}')
        if missing:
            # The command must remain valid on each lost reply in position control.
            if row.Id == 6:
                missing_samples += 1
            continue
        samples[row.Id] += 1
        if row.Id == 6:
            if last_id1_us is not None and row.TimeUS - last_id1_us > longest_gap_us:
                longest_gap_us = row.TimeUS - last_id1_us
                missing_in_longest_gap = missing_samples
            missing_samples = 0
            last_id1_us = row.TimeUS
    if min(samples.values()) < 4:
        raise AssertionError(f'Too few valid CSRV samples after fault injection: {samples}')
    if mode == 1 and longest_gap_us < 400000:
        raise AssertionError('CSRV has no gap during the burst of invalid replies')
    if mode == 2 and (longest_gap_us < 1500000 or missing_in_longest_gap < 25):
        raise AssertionError(f'Missing command-only CSRV rows, got {missing_in_longest_gap} in {longest_gap_us} us')
    print(f'CSRV feedback gap: {longest_gap_us} us, command-only samples: {missing_in_longest_gap}')
    return samples


def expect_silent(listener, gcs, notices, invalid):
    # Allow a repeat if the initial warning preceded MAVLink link activation.
    for beat in range(8):
        if gcs.wait_heartbeat(timeout=8) is None:
            raise AssertionError('No heartbeat from SITL')
        if beat >= 2 and (not invalid or notices):
            break
    if invalid:
        reason = 'Duplicate ID or channel' if invalid[0].startswith('FTS_2_ID') else 'Check MIN < TRIM < MAX'
        expected = (mavutil.mavlink.MAV_SEVERITY_WARNING, f'FTS unhealthy: {reason}')
        if not notices or any(msg != expected for msg in notices):
            raise AssertionError(f'Expected configuration warning {expected}, got {notices}')
    elif notices:
        raise AssertionError(f'Disabled driver reported a warning: {notices}')

    # The driver can reject an invalid configuration before or after opening the UART.
    listener.settimeout(0.5)
    try:
        bus, _ = listener.accept()
    except socket.timeout:
        return
    with bus:
        bus.settimeout(0.5)
        try:
            data = bus.recv(64)
        except socket.timeout:
            return
        if data:
            raise AssertionError(f'Unexpected traffic with outputs inhibited: {data.hex(" ")}')


def run(binary, mode, invalid=None):
    defaults = DEFAULTS.replace(*invalid) if invalid else DEFAULTS
    notices = []

    def handle_message(link, msg):
        if msg.get_type() == 'HEARTBEAT':
            # Activate the loopback GCS link without changing modes or arming.
            link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        elif msg.get_type() == 'STATUSTEXT' and msg.text.startswith('FTS '):
            notices.append((msg.severity, msg.text))

    with tempfile.TemporaryDirectory(prefix='sts-sitl-') as tmp, socket.socket() as listener:
        directory = Path(tmp)
        (directory / 'defaults.parm').write_text(f'FTS_MODE {mode}\n' + defaults)
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        listener.settimeout(12)
        with closing(mavutil.mavlink_connection('udpin:127.0.0.1:0')) as gcs, tempfile.TemporaryFile() as output:
            gcs.message_hooks.append(handle_message)
            command = [binary, '--model=plane', '--defaults=defaults.parm', '--rc-in-port=0',
                       f'--serial0=udpclient:127.0.0.1:{gcs.port.getsockname()[1]}', '--serial1=none',
                       f'--serial2=tcpclient:127.0.0.1:{listener.getsockname()[1]}']
            with subprocess.Popen(command, cwd=directory, stdout=output, stderr=subprocess.STDOUT) as plane:
                try:
                    if invalid or mode == 0:
                        expect_silent(listener, gcs, notices, invalid)
                        print(f'FTS_MODE={mode}, invalid={invalid} passed: no STS traffic, STATUSTEXT={notices}')
                        return
                    bus, _ = listener.accept()
                    with bus:
                        reads, writes, startup_polls = exercise(bus, mode, gcs, notices)
                except Exception:
                    output.seek(0)
                    print(output.read().decode(errors='replace')[-2000:])
                    raise
                finally:
                    plane.terminate()
                    try:
                        plane.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        plane.kill()
            samples = check_log(directory, mode, startup_polls)
        print(f'FTS_MODE={mode} passed: reads={reads}, sync writes={writes}, MAVLink OK, CSRV samples={samples}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, default=DEFAULT_BINARY, help='Path to the Plane SITL executable')
    binary = parser.parse_args().binary.resolve()
    run(binary, 1)
    run(binary, 2)
    run(binary, 0)
    run(binary, 2, invalid=('FTS_2_ID 2', 'FTS_2_ID 1'))
    run(binary, 2, invalid=('FTS_1_MIN 1700', 'FTS_1_MIN 2048'))
