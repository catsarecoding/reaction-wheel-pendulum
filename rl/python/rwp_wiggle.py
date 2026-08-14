"""
rwp_wiggle.py -- small continuous back-and-forth wiggle on the wheel while
printing + logging telemetry live. Not a real sysID run (use rwp_link.py's
--sysid-step / --sysid-chirp for that) -- this is just "prove the round trip
is alive": every tick it sends an action AND reads a fresh packet back, the
whole time, and you can watch it happen.

Uses ST_SYSID (open-loop, no balance controller needed) so it works even
though the robot can't balance yet. Board must be sitting in ST_IDLE,
physically settled, before you run this.

    python rwp_wiggle.py --port COM7
    python rwp_wiggle.py --port COM7 --amplitude 0.2 --hz 0.4 --duration 15
"""

import argparse
import csv
import math
import time

from rwp_link import RWPLink, request_sysid, STATE_NAMES


def wiggle(link: RWPLink, amplitude: float, freq_hz: float, duration_s: float,
           csv_path: str, print_every_s: float = 0.5):
    if not request_sysid(link):
        print("failed to enter ST_SYSID -- was the board sitting in ST_IDLE, settled?")
        return

    print(f"in ST_SYSID. wiggling at {amplitude:.2f} amplitude, {freq_hz:.2f} Hz, "
          f"for {duration_s:.1f}s -> {csv_path}")
    print("ctrl-C to stop early (motor gets released either way).\n")

    t_start = time.monotonic()
    last_print = 0.0
    n_rows = 0

    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_us", "state", "theta", "theta_dot", "wheel_vel",
                    "vbat", "v_applied", "action_cmd"])
        try:
            while True:
                t_elapsed = time.monotonic() - t_start
                if t_elapsed >= duration_s:
                    break

                obs = link.read_obs()
                if obs is None:
                    continue

                a = amplitude * math.sin(2.0 * math.pi * freq_hz * t_elapsed)

                w.writerow([obs.t_us, obs.state, obs.theta, obs.theta_dot,
                            obs.wheel_vel, obs.vbat, obs.v_applied, a])
                n_rows += 1

                if t_elapsed - last_print >= print_every_s:
                    last_print = t_elapsed
                    print(f"  t={t_elapsed:5.1f}s  [{STATE_NAMES[obs.state]:6s}]  "
                          f"theta={obs.theta:+.3f}  theta_dot={obs.theta_dot:+.3f}  "
                          f"wheel_vel={obs.wheel_vel:+7.1f}  vbat={obs.vbat:5.2f}V  "
                          f"cmd={a:+.2f} -> {obs.v_applied:+.2f}V")

                link.send_action(a, seq=obs.seq)
        except KeyboardInterrupt:
            print("\nstopped early.")

    link.send_action(0.0, reset=True)
    print(f"\ndone, {n_rows} rows logged, motor released.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="COM7 or /dev/rfcomm0")
    ap.add_argument("--amplitude", type=float, default=0.15,
                     help="normalized voltage amplitude, -1..1 (default 0.15, keep it small)")
    ap.add_argument("--hz", type=float, default=0.3, help="wiggle frequency, Hz (default 0.3)")
    ap.add_argument("--duration", type=float, default=10.0, help="seconds to run (default 10)")
    ap.add_argument("--out", default="wiggle_log.csv", help="CSV output path")
    args = ap.parse_args()

    link = RWPLink(args.port)
    wiggle(link, args.amplitude, args.hz, args.duration, args.out)
    link.ser.close()
