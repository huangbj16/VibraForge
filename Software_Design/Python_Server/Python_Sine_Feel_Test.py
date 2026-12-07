import argparse
import asyncio
import csv
import math
import os
import time
from datetime import datetime

import bleak
from bleak import BleakScanner, BleakClient

CHARACTERISTIC_UUID = 'f22535de-5375-44bd-8ca9-d0ea9ff9e410'
SCAN_TIMEOUT = 10.0
CONN_SETTLE = 2.0   # seconds to wait after connecting, so the connection interval request is done
PAUSE = 2.0         # seconds of stillness between renders
FRAMES_PER_WRITE = 20  # the GUI and the other scripts always send 60-byte writes
PAD = bytes([0xFF, 0xFF, 0xFF])  # the controller skips frames starting with 0xFF
RESULTS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ble_benchmark_results')

# sine firmware (Vibration_Unit.c) settings, same tables as Python_Sweep_Test.py
AMPLITUDE_PCT = [0, 1, 2, 3, 5, 6, 9, 12, 16, 21, 27, 35, 46, 59, 77, 100]  # peak sine amplitude per intensity
FREQ_HZ = [123, 145, 170, 200, 235, 275, 322, 384]

'''
Renders a slow sine envelope (default 1 Hz for 10 s) on one vibration unit, to feel how
smoothly a control unit (QT Py ESP32-S3 vs XIAO ESP32-S3) delivers a stream of intensity updates.
Several envelope frequencies (-hz 1 2 5) are played one after another, each for the full duration.
Several units (-addr 0 1 2, the default) get the same waveform: each write carries one command per
unit, so they all change level together (the controller sends them down the chain ~0.2 ms apart).

The envelope is 0.5 - 0.5 cos(2 pi f t), so it starts and ends at zero intensity. Like the GUI,
the script sends one write per tick (default 50 Hz = the GUI's 20 ms tick), with response, and
each write sets the unit's intensity:
- mapping "gui" (default): level = round(envelope * 15), what the GUI does with a signal's amplitude
- mapping "amplitude": the level whose peak amplitude is closest to envelope * 100 %
At 50 updates/s a 5 Hz envelope gets 10 updates per cycle, so faster envelopes feel steppier.

Ticks are timed from the start of each render, so a slow write delays only that update.
The vibration itself (the 123-384 Hz carrier) is generated on the vibration unit; the control unit
only forwards the updates, so a difference between control units can only come from update timing.
Every update is saved to a CSV, so a hiccup you feel can be matched to a late write.
'''

T0 = time.monotonic()

def log(msg):
    print(f'[{time.monotonic() - T0:6.2f} s] {msg}', flush=True)

def frame(group, addr, start, duty4, freq3):
    return bytes([(group & 0x0F) << 2 | (start & 1),
                  0x40 | (addr & 0x3F),
                  0x80 | (duty4 & 0x0F) << 3 | (freq3 & 0x07)])

def build_write(args, start, level):
    # the same command for every unit, padded to 60 bytes
    frames = [frame(args.group, addr, start, level if start else 0, args.freq if start else 0) for addr in args.addr]
    return b''.join(frames) + PAD * (FRAMES_PER_WRITE - len(frames))

def level_at(t, hz, mapping):
    envelope = 0.5 - 0.5 * math.cos(2 * math.pi * hz * t)
    if mapping == 'gui':
        return int(round(envelope * 15))
    return min(range(16), key=lambda level: abs(AMPLITUDE_PCT[level] - envelope * 100))

async def render(c, args, hz, repeat, rows):
    period = 1.0 / args.rate
    n = int(round(args.duration * args.rate))
    t_start = time.perf_counter()
    for k in range(n + 1):  # the last tick lands on the end of the duration
        t_sched = k * period
        await asyncio.sleep(max(0.0, t_start + t_sched - time.perf_counter()))
        level = level_at(t_sched, hz, args.mapping)
        t0 = time.perf_counter()
        err = ''
        try:
            await c.write_gatt_char(CHARACTERISTIC_UUID, build_write(args, 1, level), response=True)
        except Exception as e:  # a failed write is a result, keep going
            err = f'{type(e).__name__}: {e}'
        t1 = time.perf_counter()
        rows.append((f'{hz:g}', repeat, k, f'{t_sched:.3f}', f'{(t0 - t_start - t_sched) * 1000:.2f}', f'{(t1 - t0) * 1000:.2f}', level, err))
        if err and not c.is_connected:
            log(f'disconnected: {err}')
            return

def summarize(rows, args):
    period_ms = 1000 / args.rate
    for hz, repeat in sorted({(r[0], r[1]) for r in rows}, key=lambda k: (float(k[0]), k[1])):
        r = [x for x in rows if x[0] == hz and x[1] == repeat]
        late = sorted(float(x[4]) for x in r)
        rtt = sorted(float(x[5]) for x in r if not x[7])
        if not rtt:
            log(f'{hz} Hz, repeat {repeat}: no write succeeded')
            continue
        # an update is late when an earlier slow write pushed it past its tick
        n_late = sum(v > 5 for v in late)
        log(f'{hz} Hz, repeat {repeat}: {len(r)} updates, {len(r) - len(rtt)} failed | write median {rtt[len(rtt) // 2]:.1f} ms, '
            f'max {rtt[-1]:.1f} ms | {sum(v > period_ms for v in rtt)} writes over the {period_ms:g} ms tick, '
            f'{n_late} updates sent >5 ms late (worst {late[-1]:.1f} ms)')

async def main(args):
    name = args.control_unit_name
    log(f'bleak {getattr(bleak, "__version__", "?")}; scanning for "{name}" (up to {SCAN_TIMEOUT:.0f} s)')
    dev = await BleakScanner.find_device_by_filter(lambda d, ad: d.name == name, timeout=SCAN_TIMEOUT)
    if dev is None:
        log('control unit not found; devices seen nearby:')
        for d in await BleakScanner.discover():
            log(f'  {d.address}  {d.name}')
        raise SystemExit(1)
    log(f'found "{dev.name}" at {dev.address}; connecting')

    rows = []
    async with BleakClient(dev.address) as c:
        if c.services.get_characteristic(CHARACTERISTIC_UUID) is None:
            log(f'characteristic {CHARACTERISTIC_UUID} not found on the control unit')
            raise SystemExit(1)
        log(f'connected; rendering {", ".join(f"{hz:g}" for hz in args.sine)} Hz sine envelopes, {args.duration:g} s each, '
            f'on group {args.group}, addr {" ".join(map(str, args.addr))}, carrier {FREQ_HZ[args.freq]} Hz, {args.rate:g} updates/s, '
            f'mapping "{args.mapping}"')
        try:
            await asyncio.sleep(CONN_SETTLE)
            first = True
            for hz in args.sine:
                updates_per_cycle = args.rate / hz
                levels = sorted({level_at(k / args.rate, hz, args.mapping) for k in range(int(updates_per_cycle) + 1)})
                for repeat in range(1, args.repeat + 1):
                    if not first:
                        await asyncio.sleep(PAUSE)
                    first = False
                    log(f'{hz:g} Hz, repeat {repeat}/{args.repeat}: go ({updates_per_cycle:.1f} updates per cycle, levels used: {levels})')
                    await render(c, args, hz, repeat, rows)
                    if not c.is_connected:
                        break
                if not c.is_connected:
                    break
        finally:
            if c.is_connected:  # also stops the unit if the run is interrupted (Ctrl+C)
                try:
                    await c.write_gatt_char(CHARACTERISTIC_UUID, build_write(args, 0, 0), response=True)
                    log('stopped the units')
                except Exception as e:
                    log(f'could not send the stop command, the units may still be vibrating: {e}')
    if rows:
        summarize(rows, args)
        os.makedirs(RESULTS_DIR, exist_ok=True)
        label = args.label or 'sine' + '-'.join(f'{hz:g}' for hz in args.sine) + 'Hz'
        run = f'{datetime.now().strftime("%Y%m%d-%H%M%S")}_{name.replace(" ", "-")}_{label}'
        with open(os.path.join(RESULTS_DIR, run + '.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['sine_hz', 'repeat', 'tick', 't_sched_s', 'late_ms', 'rtt_ms', 'level', 'error'])
            w.writerows(rows)
        log(f'saved {run}.csv in {RESULTS_DIR}')

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Render a slow sine envelope on one vibration unit to feel update smoothness.')
    parser.add_argument('-uuid', '--characteristic_uuid', type=str, default=CHARACTERISTIC_UUID,
                        help='The UUID of the characteristic')
    parser.add_argument('-name', '--control_unit_name', type=str, default='QT Py ESP32-S3',
                        help='The Bluetooth name of the control unit, e.g. "XIAO ESP32-S3"')
    parser.add_argument('-label', type=str, default=None,
                        help='Short tag for this run in the results (default: the envelope frequencies, e.g. sine1-2-5Hz)')
    parser.add_argument('-group', type=int, default=0, choices=range(4), metavar='0-3', help='Chain of the units')
    parser.add_argument('-addr', type=int, nargs='+', default=[0, 1, 2], choices=range(16), metavar='0-15',
                        help='Addresses of the units on that chain, all driven with the same waveform (default: 0 1 2)')
    parser.add_argument('-freq', type=int, default=2, choices=range(8), metavar='0-7',
                        help='Carrier frequency index: ' + ', '.join(f'{i} = {hz} Hz' for i, hz in enumerate(FREQ_HZ)))
    parser.add_argument('-hz', '-sine', dest='sine', type=float, nargs='+', default=[1.0], metavar='HZ',
                        help='Envelope frequency in Hz; give several (e.g. -hz 1 2 5) to play them one after another')
    parser.add_argument('-duration', type=float, default=10.0, help='Seconds per render')
    parser.add_argument('-rate', type=float, default=50.0, help='Intensity updates per second')
    parser.add_argument('-mapping', choices=('gui', 'amplitude'), default='gui',
                        help='How the envelope becomes an intensity level (see the description at the top)')
    parser.add_argument('-repeat', type=int, default=1, help=f'How many times to render each frequency, {PAUSE:g} s apart')
    args = parser.parse_args()
    if len(set(args.addr)) != len(args.addr):
        parser.error('-addr values must be different units')
    if any(hz <= 0 or hz > args.rate / 2 for hz in args.sine):
        parser.error(f'-hz values must be above 0 and at most half the update rate ({args.rate / 2:g} Hz)')
    CHARACTERISTIC_UUID = args.characteristic_uuid
    asyncio.run(main(args))
