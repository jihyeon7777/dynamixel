#!/usr/bin/env python3
"""Read-only live monitor for the gripper motors (XC330 / X-series, Protocol 2.0).

Use it for calibration: with torque OFF, move the fingers by hand and read each
motor's raw position. Nothing is written to the motors.
Ctrl+C prints the min/max position seen per motor (= the finger's travel).

Do NOT run while gripper.launch.py is running (both need the serial port).

  python3 dxl_monitor.py                 # IDs 1 2, U2D2 by-id port, 57600
  python3 dxl_monitor.py --ids 1 2 --port /dev/ttyUSB0
"""
import argparse
import os
import signal
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

DEFAULT_PORT = '/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT7WB92T-if00-port0'
PULSE_DEG = 360.0 / 4096.0

# X-series control table (same addresses on XC330 and XC430)
ADDR = {
    'Model Number': (0, 2), 'Firmware Version': (6, 1), 'Drive Mode': (10, 1),
    'Operating Mode': (11, 1), 'Homing Offset': (20, 4), 'Current Limit': (38, 2),
    'Torque Enable': (64, 1), 'Hardware Error Status': (70, 1), 'Goal Current': (102, 2),
    'Present Input Voltage': (144, 2), 'Present Temperature': (146, 1),
}
ADDR_LIVE, LEN_LIVE = 126, 10  # Present Current(2) + Present Velocity(4) + Present Position(4)


def signed(value, nbytes):
    bits = 8 * nbytes
    return value - (1 << bits) if value & (1 << (bits - 1)) else value


def read(ph, port, dxl_id, name):
    addr, size = ADDR[name]
    fn = {1: ph.read1ByteTxRx, 2: ph.read2ByteTxRx, 4: ph.read4ByteTxRx}[size]
    value, res, err = fn(port, dxl_id, addr)
    if res != COMM_SUCCESS:
        raise IOError(f'ID {dxl_id} {name}: {ph.getTxRxResult(res)}')
    return signed(value, size) if name in ('Homing Offset', 'Goal Current') else value


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default=DEFAULT_PORT)
    ap.add_argument('--baud', type=int, default=57600)
    ap.add_argument('--ids', type=int, nargs='+', default=[1, 2])
    ap.add_argument('--rate', type=float, default=10.0, help='print rate [Hz]')
    args = ap.parse_args()

    if not os.path.exists(args.port):
        sys.exit(f'{args.port} not found. Is the U2D2 plugged in? (ls /dev/serial/by-id/)')
    port, ph = PortHandler(args.port), PacketHandler(2.0)
    if not port.openPort() or not port.setBaudRate(args.baud):
        sys.exit(f'cannot open {args.port} @ {args.baud}')

    ids = []
    for dxl_id in args.ids:
        model, res, _ = ph.ping(port, dxl_id)
        if res != COMM_SUCCESS:
            print(f'ID {dxl_id}: no response ({ph.getTxRxResult(res)})')
            continue
        info = {n: read(ph, port, dxl_id, n) for n in ADDR}
        print(f'ID {dxl_id}: model {model}, FW {info["Firmware Version"]}, '
              f'{info["Present Input Voltage"] / 10:.1f} V, {info["Present Temperature"]} C, '
              f'HW error {info["Hardware Error Status"]:#04x}')
        print(f'      Operating Mode {info["Operating Mode"]}, Drive Mode {info["Drive Mode"]}, '
              f'Homing Offset {info["Homing Offset"]}, Torque {info["Torque Enable"]}, '
              f'Goal/Limit Current {info["Goal Current"]}/{info["Current Limit"]} mA')
        if info['Torque Enable']:
            print(f'      WARNING: torque is ON on ID {dxl_id} -> fingers cannot be moved by hand')
        ids.append(dxl_id)
    if not ids:
        port.closePort()
        sys.exit('no motors found')

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    tty = sys.stdout.isatty()  # terminal: one updating line. file/pipe: one timestamped line per sample
    t0 = time.monotonic()

    lo = {i: None for i in ids}
    hi = {i: None for i in ids}
    print('\nmove the fingers by hand. Ctrl+C to stop.\n'
          'deg = (raw - 2048) * 0.088, i.e. relative to raw 2048 (= 0 rad in ROS)')
    try:
        while True:
            parts = []
            for dxl_id in ids:
                data, res, _ = ph.readTxRx(port, dxl_id, ADDR_LIVE, LEN_LIVE)
                if res != COMM_SUCCESS:
                    parts.append(f'ID{dxl_id} read fail')
                    continue
                cur = signed(data[0] | data[1] << 8, 2)
                pos = signed(int.from_bytes(bytes(data[6:10]), 'little'), 4)
                lo[dxl_id] = pos if lo[dxl_id] is None else min(lo[dxl_id], pos)
                hi[dxl_id] = pos if hi[dxl_id] is None else max(hi[dxl_id], pos)
                parts.append(f'ID{dxl_id} raw {pos:6d} ({(pos - 2048) * PULSE_DEG:+7.1f} deg) '
                             f'{cur:5d} mA')
            if tty:
                print('\r' + ' | '.join(parts) + '   ', end='', flush=True)
            else:
                print(f'{time.monotonic() - t0:7.2f}s ' + ' | '.join(parts), flush=True)
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        print('\n\nrange seen (raw / deg):')
        for dxl_id in ids:
            if lo[dxl_id] is not None:
                print(f'  ID {dxl_id}: min {lo[dxl_id]} ({(lo[dxl_id] - 2048) * PULSE_DEG:+.1f}), '
                      f'max {hi[dxl_id]} ({(hi[dxl_id] - 2048) * PULSE_DEG:+.1f}), '
                      f'travel {(hi[dxl_id] - lo[dxl_id]) * PULSE_DEG:.1f} deg')
    finally:
        port.closePort()


if __name__ == '__main__':
    main()
