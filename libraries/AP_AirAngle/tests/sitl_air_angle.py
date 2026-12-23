#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Test a disarmed Plane SITL with an emulated ESP32-C3 vane on SERIAL5."""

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
DEFAULTS = 'SERIAL5_PROTOCOL 53\nSERIAL5_BAUD 115\nLOG_DISARMED 1\nSCHED_LOOP_RATE 50\n'


def packet(payload):
    return b'\xaa\x55' + payload + bytes([sum(payload) & 0xff])


def frame(aoa, ssa):
    return packet(struct.pack('<ff', aoa, ssa))


def parameter(gcs, name, value=None):
    if value is None:
        gcs.param_fetch_one(name)
    else:
        gcs.param_set_send(name, value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    reply = gcs.recv_match(type='PARAM_VALUE', condition=f'PARAM_VALUE.param_id == "{name}"', blocking=True, timeout=4)
    if reply is None or (value is not None and reply.param_value != value):
        raise AssertionError(f'Parameter {name} (requested {value}): {reply}')
    return reply.param_value


def exercise(gcs, bus):
    def check(label, chunks, **expected):
        # Allow for the 250 ms stale timeout and telemetry already in flight.
        seen = set()
        start = time.monotonic()
        i = 0
        while time.monotonic() - start < 0.95:
            if chunks:
                bus.sendall(chunks[i % len(chunks)])
                i += 1
            time.sleep(0.01)
            while (msg := gcs.recv_match(type='NAMED_VALUE_FLOAT')) is not None:
                if not msg.name.startswith('VANE_') or time.monotonic() - start < 0.4:
                    continue
                if msg.name not in expected:
                    raise AssertionError(f'{label}: disabled channel published {msg}')
                want = expected[msg.name]
                if not (math.isclose(msg.value, want, abs_tol=0.001) or (math.isnan(want) and math.isnan(msg.value))):
                    raise AssertionError(f'{label}: wanted {want}, received {msg}')
                seen.add(msg.name)
        if seen != set(expected):
            raise AssertionError(f'{label}: missing {set(expected) - seen}')
        print(f'PASS: {label}')

    if parameter(gcs, 'VANE_MASK') != 0:
        raise AssertionError('Vane should be disabled by default')
    check('disabled by default', [frame(10, 20)])
    parameter(gcs, 'VANE_MASK', 2)
    check('SSA only, wrap through zero', [frame(math.nan, 359)], VANE_SSA=-1)
    bad = frame(0, 123)
    check('bad checksum cannot renew freshness', [bad[:-1] + bytes([bad[-1] ^ 1])], VANE_SSA=math.nan)
    good = frame(math.nan, 1)
    check('resync after noise and truncated frame', [b'\x00\xaa' + bad[:6], good[:4], good[4:]], VANE_SSA=1)
    check('UART silence', [], VANE_SSA=math.nan)
    parameter(gcs, 'VANE_MASK', 1)
    check('AOA only', [frame(7, math.nan)], VANE_AOA=7)
    check('mounting limit', [frame(180, 5)], VANE_AOA=-180)
    parameter(gcs, 'VANE_MASK', 3)
    check('SSA invalid', [frame(4, math.nan)], VANE_AOA=4, VANE_SSA=math.nan)
    check('AOA invalid', [frame(math.nan, 2)], VANE_AOA=math.nan, VANE_SSA=2)
    check('out of range', [frame(360, -1)], VANE_AOA=math.nan, VANE_SSA=math.nan)
    check('signalling NaN and infinity', [packet(struct.pack('<II', 0x7f800001, 0x7f800000))],
          VANE_AOA=math.nan, VANE_SSA=math.nan)
    parameter(gcs, 'VANE_SSA_OFS', 350)
    parameter(gcs, 'VANE_SSA_REV', 1)
    check('both channels, offset and reversal', [frame(4, 2)], VANE_AOA=4, VANE_SSA=-12)
    parameter(gcs, 'VANE_GCS_HZ', 0)
    check('telemetry muted, paired frames still logged', [frame(6, 349) + frame(8, 351)])
    parameter(gcs, 'VANE_GCS_HZ', 5)
    parameter(gcs, 'VANE_MASK', 0)
    check('disabled at runtime', [frame(10, 20)])


def check_log(directory):
    path = max((directory / 'logs').glob('*.BIN'), key=lambda p: p.stat().st_size, default=None)
    if path is None:
        raise AssertionError('No DataFlash log from SITL')
    log = DFReader.DFReader_binary(str(path))
    required = {(2, 2, None, 359, None, -1), (2, 2, None, 1, None, 1),
                (1, 1, 7, None, 7, None), (3, 1, 4, None, 4, None), (3, 2, None, 2, None, 2),
                (3, 3, 4, 2, 4, -12), (2, 0, None, None, None, None), (3, 0, None, None, None, None),
                (3, 3, 6, 349, 6, 1), (3, 3, 8, 351, 8, -1)}
    while (row := log.recv_match(type='VANE')) is not None:
        if row.Mask not in (1, 2, 3) or row.Valid & ~row.Mask or row.RawSSA == 123:
            raise AssertionError(f'Invalid channel or corrupt frame in DataFlash: {row}')
        values = (row.RawAOA, row.RawSSA, row.AOA, row.SSA)
        required.discard((row.Mask, row.Valid, *(None if math.isnan(v) else round(v, 3) for v in values)))
    if required:
        raise AssertionError(f'Missing VANE log cases: {required}')
    print('PASS: DataFlash raw angles, corrected angles and masks')


def run(binary):
    with tempfile.TemporaryDirectory(prefix='vane-sitl-') as tmp, socket.socket() as listener:
        directory = Path(tmp)
        (directory / 'defaults.parm').write_text(DEFAULTS)
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        listener.settimeout(10)
        with closing(mavutil.mavlink_connection('udpin:127.0.0.1:0')) as gcs, tempfile.TemporaryFile() as output:
            cmd = [binary, '--model=plane', '--defaults=defaults.parm', '--rc-in-port=0',
                   f'--serial0=udpclient:127.0.0.1:{gcs.port.getsockname()[1]}', '--serial1=none', '--serial2=none',
                   f'--serial5=tcpclient:127.0.0.1:{listener.getsockname()[1]}']
            with subprocess.Popen(cmd, cwd=directory, stdout=output, stderr=subprocess.STDOUT) as plane:
                try:
                    if gcs.wait_heartbeat(timeout=12) is None:
                        raise AssertionError('No heartbeat from Plane')
                    gcs.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    with listener.accept()[0] as bus:
                        bus.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        bus.settimeout(2)
                        exercise(gcs, bus)
                        bus.setblocking(False)
                        try:
                            data = bus.recv(1)
                        except BlockingIOError:
                            data = None
                        if data is not None:
                            raise AssertionError(f'Expected a silent, connected receive-only UART, got {data!r}')
                        print('PASS: no serial writes')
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
        check_log(directory)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', type=Path, default=DEFAULT_BINARY, help='Plane SITL executable')
    run(parser.parse_args().binary.resolve())
