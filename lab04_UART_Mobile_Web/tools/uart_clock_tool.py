#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""1103_UART_Mobile_Web host helper: 0xFF probe + 7-byte calibration packet, parse text frames.

Downlink (board <- PC): 0xFF boundary probe, then 7 bytes
    [YY,MM,DD,WD,HH,MM,SS]  (YY = year - 2000, WD = 1..7 Monday..Sunday)

Uplink text frames (board -> PC), CR/LF terminated:
    ENV,YYYY-MM-DD,Weekday,HH:MM:SS,T:tt.d,H:hh.h
    ERR,RETRY|ERROR,T:tt.d,H:hh.h
    ACK,<cnt>
    TIME,OK,YYYY-MM-DD HH:MM:SS | TIME,INVALID

Examples (Windows PowerShell / CMD):
  python uart_clock_tool.py --self-test
  python uart_clock_tool.py --port COM5 --hex 1A 0B 1C 06 09 29 21
  python uart_clock_tool.py --port COM5 --hex 1A 0B 1C 06 09 29 21 --burst 40 --gap 0.2

Serial assistant settings for manual checks: 115200, 8-N-1, no flow control,
text mode; turn OFF auto-newline / loop-send / local echo.
"""
import argparse
import sys
import time

WEEK = ["Monday", "Tuesday", "Wednesday", "Thursday",
        "Friday", "Saturday", "Sunday"]


def is_leap(year):
    return (year % 4 == 0 and year % 100 != 0) or year % 400 == 0


def days_in_month(year, month):
    table = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31]
    if month < 1 or month > 12:
        return 0
    if month == 2 and is_leap(year):
        return 29
    return table[month - 1]


def packet_valid(p):
    """Python mirror of PacketValid() in Core/Src/main.c."""
    year = 2000 + p[0]
    if not 1 <= p[1] <= 12:
        return False, "month out of range"
    if not 1 <= p[2] <= days_in_month(year, p[1]):
        return False, "day invalid for this month"
    if not 1 <= p[3] <= 7:
        return False, "weekday out of range"
    if p[4] > 23 or p[5] > 59 or p[6] > 59:
        return False, "hour/minute/second out of range"
    return True, "ok"


def describe(p):
    ok, why = packet_valid(p)
    date = "%04d-%02d-%02d" % (2000 + p[0], p[1], p[2])
    week = WEEK[p[3] - 1] if 1 <= p[3] <= 7 else "INVALID(%d)" % p[3]
    text = "%s  %s  %02d:%02d:%02d" % (date, week, p[4], p[5], p[6])
    return ok, why, text


def self_test():
    cases = [
        ("T2 valid sample",      [0x1A, 0x0B, 0x1C, 0x06, 0x09, 0x29, 0x21]),
        ("T3 month 13",          [0x1A, 0x0D, 0x1C, 0x06, 0x09, 0x29, 0x21]),
        ("T4 2026-02-30",        [0x1A, 0x02, 0x1E, 0x01, 0x09, 0x29, 0x21]),
        ("T5 weekday 0",         [0x1A, 0x0B, 0x1C, 0x00, 0x09, 0x29, 0x21]),
        ("T6 weekday 3 then 1",  [0x1A, 0x0B, 0x1C, 0x03, 0x09, 0x29, 0x21]),
        ("Leap 2024-02-29",      [0x18, 0x02, 0x1D, 0x01, 0x09, 0x29, 0x21]),
        ("Non-leap 2026-02-29",  [0x1A, 0x02, 0x1D, 0x01, 0x09, 0x29, 0x21]),
    ]
    for name, p in cases:
        ok, why, text = describe(p)
        print("%-22s %-8s %s  [%s]" %
              (name, "ACCEPT" if ok else "REJECT", text, why))
    print("\nThis is a LOGIC self-test of the validation rules, not a hardware test.")


def read_frames(ser, timeout):
    """Read text lines until timeout; return list of decoded stripped lines."""
    out = []
    end = time.monotonic() + timeout
    ser.timeout = 0.05
    while time.monotonic() < end:
        line = ser.readline()
        if not line:
            continue
        out.append(line.decode("utf-8", errors="ignore").strip())
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--hex", nargs=7, type=lambda x: int(x, 16),
                    metavar=("YY", "MM", "DD", "WD", "HH", "MM", "SS"),
                    help="seven HEX bytes, e.g. 1A 0B 1C 06 09 29 21")
    ap.add_argument("--burst", type=int, default=1,
                    help="send the packet N times (T8 uses 40)")
    ap.add_argument("--gap", type=float, default=0.2,
                    help="seconds between packets in burst mode")
    ap.add_argument("--read-timeout", type=float, default=1.0)
    ap.add_argument("--self-test", action="store_true",
                    help="check validation rules without hardware")
    args = ap.parse_args()

    if args.self_test:
        self_test()
        return 0
    if not args.port or not args.hex:
        ap.error("--port and --hex are required unless --self-test is used")

    try:
        import serial
    except ImportError:
        print("pyserial is required: python -m pip install pyserial", file=sys.stderr)
        return 2

    packet = bytes(args.hex)
    ok, why, text = describe(args.hex)
    print("packet: %s -> %s (%s)" %
          (" ".join("%02X" % b for b in packet), text, why))

    with serial.Serial(args.port, args.baud, bytesize=8, parity="N",
                       stopbits=1, timeout=0.05, rtscts=False, dsrdtr=False) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        for i in range(args.burst):
            # 0xFF probe restores the boundary, then the real 7-byte packet.
            ser.write(bytes([0xFF]) + packet)
            frames = read_frames(ser, args.read_timeout)
            acks = [f for f in frames if f.startswith("ACK")]
            times = [f for f in frames if f.startswith("TIME")]
            envs = [f for f in frames if f.startswith("ENV")]
            print("[%02d/%02d] ACK=%d  TIME=%s  ENV=%d" %
                  (i + 1, args.burst, len(acks),
                   times[-1] if times else "-", len(envs)))
            for f in frames:
                print("        " + f)
            if i + 1 < args.burst:
                time.sleep(args.gap)
    return 0


if __name__ == "__main__":
    sys.exit(main())
