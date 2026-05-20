#!/usr/bin/env python3
import argparse
import csv
import os
import re
import sys
import time

try:
    import serial
except ImportError:
    print("Missing dependency: pyserial")
    print("Install with: pip install pyserial")
    sys.exit(1)

COLOR_RE = re.compile(r"R:\s*(\d+)\s+G:\s*(\d+)\s+B:\s*(\d+)\s+C:\s*(\d+)")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Log TCS34725 color samples for a fixed duration and save CSV."
    )
    parser.add_argument("--port", default="/dev/cu.usbmodem1301", help="Serial port path")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate")
    parser.add_argument("--seconds", type=float, default=10.0, help="Log duration")
    parser.add_argument(
        "--output",
        default="color_log.csv",
        help="Output CSV file path",
    )
    parser.add_argument(
        "--command",
        default="color loop",
        help="Command to send before logging (e.g. 'color loop' or 'color drive')",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    out_path = os.path.abspath(args.output)
    samples = []

    with serial.Serial(args.port, args.baud, timeout=0.1) as ser:
        # Give the USB CDC link a moment to settle.
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        ser.write((args.command + "\n").encode("ascii"))
        ser.flush()

        start = time.monotonic()
        end = start + args.seconds

        while time.monotonic() < end:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue

            match = COLOR_RE.search(raw)
            if not match:
                continue

            r, g, b, c = (int(x) for x in match.groups())
            t = time.monotonic() - start
            samples.append((t, r, g, b, c, raw))

        # Send Enter to stop "color loop" / "color drive".
        ser.write(b"\n")
        ser.flush()

    with open(out_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "r", "g", "b", "c", "raw_line"])
        writer.writerows(samples)

    print(f"Saved {len(samples)} samples to {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
