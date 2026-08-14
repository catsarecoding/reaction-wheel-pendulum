"""
bt_term.py -- dumb line terminal over the Bluetooth SPP port.

For talking to the older text-command sketches (rwp_spintest, v9_kickstart,
v13) which take commands like "V60" / "T" / "COAST" rather than the packed
binary protocol rwp_link.py speaks. Type a line, hit enter, it goes out;
anything the board sends is printed as it arrives.

    python bt_term.py --port COM9
    python bt_term.py --port COM9 --log spin.csv    # also tee output to a file

rwp_spintest quick reference:
    T          status (mode, velocity, target, vbat, enabled)
    V60        closed-loop velocity target, 60 rad/s
    V0 / STOP  target zero, stays enabled (braked)
    COAST60    spin to 60 rad/s, hold 2 s, cut phases, log the decay
               -> straight decay = Coulomb friction, curved = viscous
    ACCEL3     from rest, measures J_w itself
    OFF        disable the motor

Ctrl-C to quit.
"""

import argparse
import sys
import threading

import serial


def reader(ser, logfile):
    """Print everything the board sends. Runs in its own thread so typing
    never blocks receiving -- these sketches stream CSV during a test."""
    buf = b""
    while True:
        try:
            n = ser.in_waiting
            chunk = ser.read(n if n else 1)
        except Exception:
            return
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            text = line.decode("utf-8", "replace").rstrip("\r")
            print(text, flush=True)
            if logfile:
                logfile.write(text + "\n")
                logfile.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--log", help="tee everything received to this file too")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    logfile = open(args.log, "w") if args.log else None

    print(f"connected on {args.port}. type commands, ctrl-C to quit.")
    print("try 'T' first -- if it answers, the link and the sketch are both alive.\n")

    threading.Thread(target=reader, args=(ser, logfile), daemon=True).start()

    try:
        for line in sys.stdin:
            ser.write(line.strip().encode() + b"\n")
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.write(b"OFF\n")   # leave the motor disabled on the way out
        except Exception:
            pass
        ser.close()
        if logfile:
            logfile.close()
        print("\nclosed. (sent OFF)")


if __name__ == "__main__":
    main()
