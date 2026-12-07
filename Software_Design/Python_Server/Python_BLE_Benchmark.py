import argparse
import asyncio
import csv
import math
import os
import re
import threading
import time
import warnings
from datetime import datetime

import bleak
from bleak import BleakScanner, BleakClient

CHARACTERISTIC_UUID = 'f22535de-5375-44bd-8ca9-d0ea9ff9e410'
SCAN_TIMEOUT = 10.0
SERIAL_BAUD = 500000   # Serial.begin() in the control unit sketches
SERIAL_SETTLE = 3.0    # seconds to wait after opening the port, in case opening it reset the board
CONN_SETTLE = 2.0      # seconds to wait after connecting, so the connection interval request is done
FREQ = 2              # frequency index 0-7 (170 Hz), same as Python_Sweep_Test.py
FRAMES_PER_WRITE = 20  # the GUI and the other scripts always send 60-byte writes
PADDING = bytes([0xFF, 0xFF, 0xFF])  # the controller skips frames starting with 0xFF
RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ble_benchmark_results')

'''
Compares the Bluetooth link of two control units (QT Py ESP32-S3 vs XIAO ESP32-S3).
Both phases write with response, like the GUI, and time each write on this computer.
1. latency: N writes on a fixed schedule, one per PERIOD ms (20 ms = the GUI timeline tick).
2. throughput: writes sent back to back for DURATION s.
Each write carries CMDS start commands, spread over the 4 chains (chain i % 4, address i // 4),
padded to 60 bytes, so the units vibrate during the test and the radio sees the real supply load.
All commanded units are stopped at the end, also on Ctrl+C.

Before the phases, it waits for the connection interval request to finish and sends one untimed
warm-up write, since the first write after connecting is several times slower.

With -serial, the script also reads the control unit's USB serial log, which prints
"Timestamp: ... ms, Data = 60 bytes, # = N" for every write it receives, and checks that the
board received as many writes as this computer saw acknowledged. It also takes the connection
interval from the log ("connection interval: ... ms") and saves the whole log next to the CSV.

Each run saves every write to a CSV and appends one line per phase to summary.csv,
so the runs of both boards end up in one table.
'''

T0 = time.monotonic()

def log(msg):
    print(f'[{time.monotonic() - T0:6.2f} s] {msg}', flush=True)

def frame(group, addr, start, duty4, freq3):
    return bytes([(group & 0x0F) << 2 | (start & 1),
                  0x40 | (addr & 0x3F),
                  0x80 | (duty4 & 0x0F) << 3 | (freq3 & 0x07)])

def build_write(cmds, start, intensity):
    frames = [frame(i % 4, i // 4, start, intensity if start else 0, FREQ if start else 0) for i in range(cmds)]
    return b''.join(frames) + PADDING * (FRAMES_PER_WRITE - cmds)

def pct(sorted_values, p):
    # nearest-rank percentile
    return sorted_values[max(0, math.ceil(p / 100 * len(sorted_values)) - 1)]

class DeviceLog:
    '''Counts the writes the control unit reports on its USB serial log, and saves the log.'''
    WRITE_LINE = re.compile(r'Timestamp: \d+ ms, Data = \d+ bytes, # = \d+')
    INTERVAL_LINE = re.compile(r'connection interval: ([\d.]+) ms')

    def __init__(self, port, log_path):
        import serial  # pyserial, only needed with -serial
        self.ser = serial.Serial(port, SERIAL_BAUD, timeout=0.2)
        self.file = open(log_path, 'w')
        self.writes = 0
        self.wrong_length = 0
        self.interval_ms = ''  # the last one the board reported
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

    def read_loop(self):
        while self.running:
            try:
                line = self.ser.readline().decode('latin-1')
            except Exception as e:
                log(f'serial read failed: {e}')
                return
            if not line:
                continue
            self.file.write(f'{time.monotonic() - T0:9.3f}  {line.rstrip()}\n')
            with self.lock:
                self.writes += len(self.WRITE_LINE.findall(line))
                # the sketch prints WRONG LENGTH without a newline, so it can share a line with the next write
                self.wrong_length += line.count('WRONG LENGTH')
                for ms in self.INTERVAL_LINE.findall(line):
                    self.interval_ms = float(ms)
                    log(f'board reports a connection interval of {ms} ms')
            if 'host refused' in line:
                log(f'board: {line.strip()}')

    def snapshot(self):
        with self.lock:
            return self.writes, self.wrong_length

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.ser.close()
        self.file.close()

async def timed_write(c, payload):
    t0 = time.perf_counter()
    try:
        await c.write_gatt_char(CHARACTERISTIC_UUID, payload, response=True)
        err = ''
    except Exception as e:  # a failed write is a result, keep going
        err = f'{type(e).__name__}: {e}'
    return t0, (time.perf_counter() - t0) * 1000, err

async def latency_phase(c, payload, n, period_s, rows):
    log(f'latency: {n} writes, one every {period_s * 1000:.0f} ms (~{n * period_s:.0f} s)')
    t_start = time.perf_counter()
    for i in range(n):
        # timed from the phase start, so a slow write doesn't shift the rest of the schedule
        await asyncio.sleep(max(0.0, t_start + i * period_s - time.perf_counter()))
        t0, rtt, err = await timed_write(c, payload)
        rows.append(('latency', i, t0 - t_start, rtt, err))
        if err and not c.is_connected:
            log(f'disconnected after {i + 1} writes: {err}')
            break
        if (i + 1) % 500 == 0:
            log(f'  {i + 1}/{n} writes')
    return time.perf_counter() - t_start

async def throughput_phase(c, payload, duration, rows):
    log(f'throughput: writes back to back for {duration:.0f} s')
    t_start = time.perf_counter()
    i = 0
    while time.perf_counter() - t_start < duration:
        t0, rtt, err = await timed_write(c, payload)
        rows.append(('throughput', i, t0 - t_start, rtt, err))
        i += 1
        if err and not c.is_connected:
            log(f'disconnected after {i} writes: {err}')
            break
    return time.perf_counter() - t_start

def summarize(phase, rows, elapsed, args, device):
    rtts = sorted(r[3] for r in rows if not r[4])
    s = {
        'phase': phase,
        'sent': len(rows),
        'ok': len(rtts),
        'failed': len(rows) - len(rtts),
        'median_ms': round(pct(rtts, 50), 2) if rtts else '',
        'p95_ms': round(pct(rtts, 95), 2) if rtts else '',
        'p99_ms': round(pct(rtts, 99), 2) if rtts else '',
        'max_ms': round(rtts[-1], 2) if rtts else '',
        'over_period': sum(r > args.period for r in rtts) if phase == 'latency' else '',
        'writes_per_s': round(len(rtts) / elapsed, 1) if phase == 'throughput' else '',
        'commands_per_s': round(len(rtts) * args.cmds / elapsed, 1) if phase == 'throughput' else '',
        'device_writes': device[0] if device else '',
        'device_wrong_length': device[1] if device else '',
    }
    if not rtts:
        log(f'{phase}: no write succeeded')
        return s
    line = (f'{phase:<10} {s["ok"]}/{s["sent"]} ok | median {s["median_ms"]} ms, p95 {s["p95_ms"]}, '
            f'p99 {s["p99_ms"]}, max {s["max_ms"]}')
    if phase == 'latency':
        line += f' | {s["over_period"]} over the {args.period:g} ms period'
    else:
        line += f' | {s["writes_per_s"]} writes/s = {s["commands_per_s"]} commands/s'
    if device:
        line += f' | board received {device[0]}' + (f', {device[1]} wrong length' if device[1] else '')
        if device[0] != s['ok']:
            line += f'  <-- MISMATCH with {s["ok"]} acknowledged'
    log(line)
    return s

def read_mtu(c):
    # bleak warns and returns 23 when the backend doesn't know the negotiated MTU
    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter('always')
        mtu = c.mtu_size
    return '' if w else mtu

def save(args, run, mtu, interval_ms, rows, summaries):
    with open(os.path.join(RESULTS_DIR, run + '.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['phase', 'index', 't_send_s', 'rtt_ms', 'error'])
        w.writerows((p, i, f'{t:.6f}', f'{r:.3f}', e) for p, i, t, r, e in rows)
    summary_path = os.path.join(RESULTS_DIR, 'summary.csv')
    head = {'run': run, 'board': args.control_unit_name, 'label': args.label, 'mtu': mtu,
            'interval_ms': interval_ms, 'cmds_per_write': args.cmds, 'period_ms': args.period}
    fields = list(head) + list(summaries[0])
    old_rows = []
    if os.path.exists(summary_path):
        with open(summary_path, newline='') as f:
            reader = csv.DictReader(f)
            if reader.fieldnames != fields:  # written by an older version: rewrite it with the new columns
                old_rows = list(reader)
    mode = 'w' if old_rows or not os.path.exists(summary_path) else 'a'
    with open(summary_path, mode, newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, restval='', extrasaction='ignore')
        if mode == 'w':
            w.writeheader()
            w.writerows(old_rows)
        for s in summaries:
            w.writerow({**head, **s})
    log(f'saved {run}.csv and appended to summary.csv in {RESULTS_DIR}')

async def main(args):
    os.makedirs(RESULTS_DIR, exist_ok=True)
    run = f'{datetime.now().strftime("%Y%m%d-%H%M%S")}_{args.control_unit_name.replace(" ", "-")}_{args.label}'
    device_log = None
    if args.serial:
        device_log = DeviceLog(args.serial, os.path.join(RESULTS_DIR, run + '_board.log'))
        log(f'reading the board log on {args.serial}; waiting {SERIAL_SETTLE:.0f} s in case opening it reset the board')
        await asyncio.sleep(SERIAL_SETTLE)

    name = args.control_unit_name
    log(f'bleak {getattr(bleak, "__version__", "?")}; scanning for "{name}" (up to {SCAN_TIMEOUT:.0f} s)')
    dev = await BleakScanner.find_device_by_filter(lambda d, ad: d.name == name, timeout=SCAN_TIMEOUT)
    if dev is None:
        log('control unit not found; devices seen nearby:')
        for d in await BleakScanner.discover():
            log(f'  {d.address}  {d.name}')
        raise SystemExit(1)
    log(f'found "{dev.name}" at {dev.address}; connecting')

    rows, summaries = [], []
    async with BleakClient(dev.address) as c:
        if c.services.get_characteristic(CHARACTERISTIC_UUID) is None:
            log(f'characteristic {CHARACTERISTIC_UUID} not found on the control unit')
            raise SystemExit(1)
        mtu = read_mtu(c)
        log(f'connected; MTU {mtu or "not reported by bleak, check btmon"}; '
            f'{args.cmds} start commands per write at intensity {args.intensity}')
        start = build_write(args.cmds, 1, args.intensity)
        try:
            await asyncio.sleep(CONN_SETTLE)
            _, rtt, err = await timed_write(c, start)
            log(f'warm-up write: {rtt:.1f} ms {err}')
            for phase in ('latency', 'throughput'):
                phase_rows = []
                before = device_log.snapshot() if device_log else None
                if phase == 'latency':
                    elapsed = await latency_phase(c, start, args.n, args.period / 1000, phase_rows)
                else:
                    elapsed = await throughput_phase(c, start, args.duration, phase_rows)
                await asyncio.sleep(1.0)  # let the board's last log lines arrive and the link settle
                device = None
                if device_log:
                    after = device_log.snapshot()
                    device = (after[0] - before[0], after[1] - before[1])
                summaries.append(summarize(phase, phase_rows, elapsed, args, device))
                rows += phase_rows
                if not c.is_connected:
                    break
        finally:
            if c.is_connected:  # also stops the units if the run is interrupted (Ctrl+C)
                try:
                    await c.write_gatt_char(CHARACTERISTIC_UUID, build_write(args.cmds, 0, 0), response=True)
                    log('stopped all commanded units')
                except Exception as e:
                    log(f'could not send the stop command, units may still be vibrating: {e}')
    interval_ms = ''
    if device_log:
        interval_ms = device_log.interval_ms
        device_log.close()
        log(f'saved the board log to {run}_board.log')
    if summaries:
        save(args, run, mtu, interval_ms, rows, summaries)

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Measure BLE write latency and throughput of a control unit.')
    parser.add_argument('-uuid', '--characteristic_uuid', type=str, default=CHARACTERISTIC_UUID,
                        help='The UUID of the characteristic')
    parser.add_argument('-name', '--control_unit_name', type=str, default='QT Py ESP32-S3',
                        help='The Bluetooth name of the control unit, e.g. "XIAO ESP32-S3"')
    parser.add_argument('-label', type=str, default='bench',
                        help='Short tag for this run in the results, e.g. bench-1m or worn-4m')
    parser.add_argument('-serial', type=str, default=None,
                        help='The control unit\'s USB serial port, e.g. /dev/ttyACM0, to count the writes it received')
    parser.add_argument('-n', type=int, default=2000, help='Writes in the latency phase')
    parser.add_argument('-period', type=float, default=20.0, help='Milliseconds between latency writes')
    parser.add_argument('-duration', type=float, default=30.0, help='Seconds of the throughput phase')
    parser.add_argument('-cmds', type=int, default=4, choices=range(1, FRAMES_PER_WRITE + 1), metavar='1-20',
                        help='Start commands per write, spread over the 4 chains')
    parser.add_argument('-intensity', type=int, default=8, choices=range(16), metavar='0-15',
                        help='Intensity of the start commands')
    args = parser.parse_args()
    CHARACTERISTIC_UUID = args.characteristic_uuid
    asyncio.run(main(args))
