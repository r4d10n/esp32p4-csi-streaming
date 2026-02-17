#!/usr/bin/env python3
"""
ASCII Video Viewer for ESP32-P4 Camera

Connects to the board's USB serial, resizes the terminal to fit the
ASCII frame, and streams the raw output. Ctrl+C to quit cleanly.
"""

import sys
import os
import signal
import argparse

try:
    import serial
except ImportError:
    print("Install pyserial:  pip install pyserial")
    sys.exit(1)

# Must match the #defines in main.c
DEFAULT_COLS = 160
DEFAULT_ROWS = 50   # 48 ASCII rows + status line + margin


def cleanup(*_):
    sys.stdout.write("\033[?25h\n")  # restore cursor
    sys.stdout.flush()
    sys.exit(0)


def main():
    parser = argparse.ArgumentParser(description="ESP32-P4 ASCII Camera Viewer")
    parser.add_argument("-p", "--port", default="/dev/ttyACM0")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    parser.add_argument("--cols", type=int, default=DEFAULT_COLS)
    parser.add_argument("--rows", type=int, default=DEFAULT_ROWS)
    parser.add_argument("--no-resize", action="store_true",
                        help="Don't try to resize the terminal")
    args = parser.parse_args()

    signal.signal(signal.SIGINT, cleanup)
    signal.signal(signal.SIGTERM, cleanup)

    # Attempt to resize terminal to fit the ASCII frame
    if not args.no_resize:
        sys.stdout.write(f"\033[8;{args.rows};{args.cols}t")
        sys.stdout.flush()

    ts = os.get_terminal_size()
    if ts.columns < args.cols or ts.lines < args.rows:
        print(f"Terminal is {ts.columns}x{ts.lines}, "
              f"need {args.cols}x{args.rows}")
        print("Resize your terminal or output may wrap.")
        print()

    print(f"Connecting to {args.port} @ {args.baud} ...")

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1)
    except serial.SerialException as e:
        print(f"Error: {e}")
        sys.exit(1)

    print("Connected — streaming. Ctrl+C to quit.\n")

    try:
        out = sys.stdout.buffer
        while True:
            n = ser.in_waiting or 1
            data = ser.read(n)
            if data:
                out.write(data)
                out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        cleanup()


if __name__ == "__main__":
    main()
