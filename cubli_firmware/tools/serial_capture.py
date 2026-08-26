#!/usr/bin/env python3
"""Dumb serial capture for Cubli CSV telemetry (MCSV / BCSV lines).

`idf.py monitor` is an interactive debugger: it does ANSI-colour conversion that
crashes on Windows (cp1252) the moment a stray serial byte appears, and it writes
console-encoded output. For LOGGING telemetry to a file that machinery is only a
liability. This just reads lines and writes clean UTF-8, echoing to the screen so
you can still watch live (e.g. the omega-sign check during characterization).

Usage:
    python serial_capture.py COM5 motor_char.log
    python serial_capture.py COM5 balance_run.log --no-reset

By default it pulses DTR/RTS to reset the board into RUN mode, so capture starts
from boot and catches the CSV header. If your board's auto-reset circuit differs
and it doesn't restart, pass --no-reset and tap the EN button yourself.
"""
import argparse
import sys
import time

try:
    import serial  # pyserial, ships with ESP-IDF
except ImportError:
    sys.exit("pyserial not found. Run this from an IDF-exported shell, "
             "or install it: pip install pyserial")


def reset_run(ser):
    """Classic ESP32 auto-reset into RUN mode (IO0 high through boot).

    RTS drives EN (reset, active-low via the devkit transistor); DTR drives IO0
    (boot select). Holding IO0 high while releasing EN gives a normal boot, not
    download mode.
    """
    ser.setDTR(False)   # IO0 high
    ser.setRTS(True)    # EN low: hold in reset
    time.sleep(0.1)
    ser.setRTS(False)   # EN high: release -> normal boot
    time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description="Capture Cubli serial telemetry to UTF-8.")
    ap.add_argument("port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("outfile", help="log file to write (overwritten)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-reset", action="store_true",
                    help="don't toggle DTR/RTS; press EN yourself to restart the run")
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=1) as ser, \
            open(args.outfile, "w", encoding="utf-8", newline="") as f:
        if not args.no_reset:
            reset_run(ser)
        print(f"Capturing {args.port} @ {args.baud} -> {args.outfile}   (Ctrl-C to stop)")
        try:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                # errors='replace' turns an undecodable byte into U+FFFD instead
                # of crashing, and it is written as clean UTF-8 either way.
                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                print(line)
                f.write(line + "\n")
                f.flush()
        except KeyboardInterrupt:
            print("\nStopped.")


if __name__ == "__main__":
    main()
