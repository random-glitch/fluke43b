#!/usr/bin/env python3
"""Probe the Fluke 43B optical link: send a command, dump the raw reply."""
import argparse
import sys
import time

import serial


def try_baud(port, baud, command, timeout=1.5):
    try:
        ser = serial.Serial(
            port,
            baudrate=baud,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=timeout,
            xonxoff=False,
            rtscts=False,
            dsrdtr=False,
        )
    except serial.SerialException as exc:
        print(f"  cannot open {port}: {exc}")
        return None

    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        ser.write(command.encode("ascii") + b"\r")
        ser.flush()
        time.sleep(0.3)
        data = ser.read(4096)
        return data
    finally:
        ser.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--cmd", default="ID")
    ap.add_argument("--baud", type=int, default=None,
                    help="single baud; default tries the documented set")
    args = ap.parse_args()

    bauds = [args.baud] if args.baud else [1200, 2400, 4800, 9600, 19200]

    for baud in bauds:
        print(f"[{baud} baud] sending {args.cmd!r} ...", flush=True)
        data = try_baud(args.port, baud, args.cmd)
        if data is None:
            return 2
        if not data:
            print("  <no reply>")
            continue
        print(f"  raw ({len(data)} bytes): {data!r}")
        try:
            print(f"  text: {data.decode('ascii', 'replace')!r}")
        except Exception:
            pass
        # A sane reply starts with a single ack digit 0-4
        if data[:1] in b"01234":
            print(f"  --> looks like a valid reply at {baud} baud")
            return 0
        print("  --> garbage / wrong baud (or cable not seated)")
    return 1


if __name__ == "__main__":
    sys.exit(main())
