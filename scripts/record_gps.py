#!/usr/bin/env python3
"""Record one SIM28 NMEA stream. Match GGA/RMC UTC fields across receivers."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("receiver", choices=["mobile", "base_a", "base_b"])
    parser.add_argument("port", help="Serial device, preferably a stable by-id path")
    parser.add_argument("--baud", type=int, help="Default: mobile 9600, bases 115200")
    args = parser.parse_args()
    baud = args.baud or (9600 if args.receiver == "mobile" else 115200)
    folder = Path.home() / "taxi_gps"
    folder.mkdir(exist_ok=True)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    path = folder / f"{args.receiver}_{stamp}.nmea"
    count = 0
    with serial.Serial(args.port, baud, timeout=1, exclusive=True) as port:
        with path.open("xb") as output:
            print(f"{args.port} @ {baud} -> {path}", flush=True)
            last_report = time.monotonic()
            try:
                while True:
                    data = port.read(port.in_waiting or 1)
                    if data:
                        output.write(data)
                        count += data.count(b"\n")
                    if time.monotonic() - last_report >= 5:
                        output.flush()
                        print(f"{count} lines, {output.tell()} bytes", flush=True)
                        last_report = time.monotonic()
            except KeyboardInterrupt:
                print(f"Stopped: {count} lines saved to {path}")


if __name__ == "__main__":
    try:
        main()
    except OSError as error:
        raise SystemExit(str(error))
