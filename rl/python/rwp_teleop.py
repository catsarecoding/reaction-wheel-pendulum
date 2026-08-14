"""
rwp_teleop.py -- keyboard motor control + full telemetry logging, for
building the digital twin.

Runs the board in ST_SYSID (open loop, no balance controller involved, so
it works fine on a robot that can't balance yet). Every tick it reads a
telemetry packet, applies whatever the keyboard has asked for, and writes
a CSV row. Nothing is thrown away -- the log is the deliverable.

    python rwp_teleop.py --port COM9
    python rwp_teleop.py --port COM9 --out run3.csv --max 0.6

CONTROLS
  k          KICK TEST -- full scale for 0.6 s. Start here: it answers
             "can the motor move at all right now" with no tuning involved.
  a / d      drive negative / positive, one step per press
  A / D      drive negative / positive, LARGE step
  1..5       jump straight to 20/40/60/80/100% of max
  s          zero volts, phases still driven  (back-EMF brake)
  x          COAST -- phases open, motor freewheels (drops to IDLE)
  space      same as x, panic version
  r          re-arm into ST_SYSID after a coast/fault

  t          scripted STEP   at current level, 2 s
  c          scripted CHIRP  0.2 -> 3 Hz over 8 s at current level
  b          scripted BRAKE TEST: spin up 1.5 s, then cut to coast
  p          PENDULUM RELEASE: 0 V and just log 6 s (displace it by hand first)

  h          reprint this help
  q          quit cleanly (motor released, CSV flushed)

WHY THE SCRIPTED ONES MATTER
Keyboard input is a few Hz at best and never twice the same. That's fine
for poking at the plant, but a twin fit wants excitation with known,
repeatable frequency content -- that's what t/c/b/p are for. Do the manual
exploring first, then capture a few scripted runs and fit against those.

THE FOUR EXPERIMENTS THAT ACTUALLY IDENTIFY THE PLANT
  p  pendulum free decay  -> MGL/J1 from the oscillation period, plus
                             pendulum friction from the envelope decay
  b  wheel spin-down      -> Jw and wheel friction, with the pendulum
                             barely involved
  t  voltage step         -> kvt (volts to torque) from initial wheel accel
  c  chirp                -> everything at once, good for validating a fit
                             that was made from the other three
"""

import argparse
import csv
import math
import sys
import time

from rwp_link import RWPLink, request_sysid, STATE_NAMES, ST_SYSID, ST_IDLE, ST_FAULT

# ---------------------------------------------------------------- keyboard
# Non-blocking single-key reads. The board is in lockstep: it sends a packet
# then BLOCKS waiting for our reply, so anything that stalls this loop
# (input(), a blocking getch) stalls the control loop and trips its timeout.
if sys.platform == "win32":
    import msvcrt

    class KeyPoller:
        def __enter__(self):
            return self

        def __exit__(self, *a):
            pass

        def poll(self):
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getch()
            if ch in (b"\x00", b"\xe0"):   # arrow/function key prefix
                msvcrt.getch()             # swallow the second byte
                return None
            if ch == b"\x03":
                raise KeyboardInterrupt
            try:
                return ch.decode("utf-8", "ignore")
            except Exception:
                return None
else:
    import select
    import termios
    import tty

    class KeyPoller:
        def __enter__(self):
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            return self

        def __exit__(self, *a):
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

        def poll(self):
            if select.select([sys.stdin], [], [], 0)[0]:
                return sys.stdin.read(1)
            return None


HELP = __doc__.split("CONTROLS", 1)[1].split("WHY THE SCRIPTED")[0]

# The board maps normalized [-1,1] onto its own dynamic ceiling, which is
# min(V_LIMIT_ABS_MAX=6.0, vbat - 0.6). On a healthy 3S pack that's the 6.0
# cap, so this is only used for the on-screen volts estimate.
V_FULL_SCALE = 6.0

# Increments were 0.05/0.20, which at the old default --max 0.5 meant a
# single 'a' press asked for 0.3 V. Across ~13.25 ohm of phase resistance
# that's ~23 mA -- nowhere near enough to break stiction on a gimbal motor,
# so early presses did visibly nothing and it looked broken. These are sized
# so one press is actually a physically meaningful change.
STEP_SMALL = 0.10
STEP_BIG = 0.25


class Teleop:
    def __init__(self, link: RWPLink, writer, max_cmd: float):
        self.link = link
        self.w = writer
        self.max = max_cmd
        self.level = 0.0        # current manual command, normalized
        self.mode = "manual"    # manual | step | chirp | brake | release
        self.mode_t0 = 0.0
        self.mode_level = 0.0
        self.event = "start"
        self.coasting = False
        self.armed = True
        # Notices go INSIDE the status line, not as separate prints. The
        # status line rewrites itself with \r several times a second, so a
        # plain print() of "level -> 0.15" was being erased within ~250 ms
        # and keypresses looked like they'd done nothing at all.
        self.notice = ""
        self.notice_t = -99.0

    # -------------------------------------------------------------- helpers
    def clamp(self, v):
        return max(-self.max, min(self.max, v))

    def say(self, msg, t):
        self.notice = msg
        self.notice_t = t

    def set_level(self, v, tag, t):
        self.level = self.clamp(v)
        self.mode = "manual"
        self.event = tag
        self.say(f"level {self.level:+.2f} (~{self.level * V_FULL_SCALE:+.1f} V)", t)

    def begin(self, mode, t, tag, level=None):
        self.mode = mode
        self.mode_t0 = t
        self.mode_level = self.level if level is None else level
        self.event = tag
        self.say(tag, t)

    def coast(self):
        """Phases OPEN. Genuinely different from commanding 0 V: no back-EMF
        braking, the wheel freewheels. This is the one that gives a clean
        mechanical-friction measurement, so it's worth having as its own
        control rather than pretending 0 V is the same thing."""
        self.link.send_action(0.0, reset=True)
        self.level = 0.0
        self.mode = "manual"
        self.coasting = True
        self.armed = False
        self.event = "coast"
        self.say("COAST -- phases open. press 'r' to re-arm.", self.notice_t + 99)

    def rearm(self, t):
        if request_sysid(self.link):
            self.coasting = False
            self.armed = True
            self.event = "rearm"
            self.say("re-armed, in ST_SYSID", t)
        else:
            self.say("RE-ARM FAILED -- board wasn't in ST_IDLE", t)

    # ------------------------------------------------------------ key input
    def handle(self, k, t):
        if k == "q":
            return False
        elif k == "h":
            print("\n" + HELP)
        elif k == "a":
            self.set_level(self.level - STEP_SMALL, "key_a", t)
        elif k == "d":
            self.set_level(self.level + STEP_SMALL, "key_d", t)
        elif k == "A":
            self.set_level(self.level - STEP_BIG, "key_A_big", t)
        elif k == "D":
            self.set_level(self.level + STEP_BIG, "key_D_big", t)
        elif k in "12345":
            self.set_level(self.max * int(k) / 5.0, f"key_preset{k}", t)
        elif k == "s":
            self.set_level(0.0, "key_stop_0V", t)
        elif k == "k":
            # Straight to full scale for 0.6 s. Deliberately crude: this is
            # the "is the motor physically capable of moving right now"
            # question, separated from any question about tuning or levels.
            self.begin("kick", t, "KICK TEST -- full scale 0.6 s", self.max)
        elif k in ("x", " "):
            self.coast()
        elif k == "r":
            self.rearm(t)
        elif k == "t":
            self.begin("step", t, f"SCRIPTED STEP at {self.level:+.2f} for 2.0 s")
        elif k == "c":
            lvl = self.level if abs(self.level) > 1e-3 else self.max * 0.4
            self.begin("chirp", t, f"SCRIPTED CHIRP 0.2->3 Hz, 8 s, amp {abs(lvl):.2f}", abs(lvl))
        elif k == "b":
            lvl = self.level if abs(self.level) > 1e-3 else self.max * 0.6
            self.begin("brake", t, f"BRAKE TEST: spin up {lvl:+.2f} for 1.5 s then coast", lvl)
        elif k == "p":
            self.set_level(0.0, "key_release", t)
            self.begin("release", t, "PENDULUM RELEASE: 0 V, logging 6 s")
        return True

    # ----------------------------------------------------------- excitation
    def action(self, t):
        """Normalized command for this tick, from whatever mode is active."""
        if not self.armed:
            return 0.0
        e = t - self.mode_t0

        if self.mode == "kick":
            if e > 0.6:
                self.mode = "manual"
                self.level = 0.0
                self.say("kick done", t)
                return 0.0
            return self.mode_level

        if self.mode == "step":
            if e > 2.0:
                self.mode = "manual"
                self.say("step done", t)
                return self.level
            return self.mode_level

        if self.mode == "chirp":
            dur, f0, f1 = 8.0, 0.2, 3.0
            if e > dur:
                self.mode = "manual"
                self.level = 0.0
                self.say("chirp done", t)
                return 0.0
            k = (f1 - f0) / dur
            return self.mode_level * math.sin(2 * math.pi * (f0 * e + 0.5 * k * e * e))

        if self.mode == "brake":
            if e > 1.5:
                self.mode = "manual"
                self.coast()          # cut to open phases, the point of the test
                return 0.0
            return self.mode_level

        if self.mode == "release":
            if e > 6.0:
                self.mode = "manual"
                self.say("release capture done", t)
            return 0.0

        return self.level


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--out", default="teleop_log.csv")
    ap.add_argument("--max", type=float, default=0.8,
                     help="max |normalized command|, 1.0 = the board's full dynamic ceiling "
                          "(~6 V). default 0.8 (~4.8 V) -- a gimbal motor through 13.25 ohm "
                          "needs real voltage to break stiction, so timid caps just look broken.")
    args = ap.parse_args()

    link = RWPLink(args.port)

    print("waiting for the board... (must be sitting in ST_IDLE)")
    if not request_sysid(link):
        print("could not enter ST_SYSID. Is it in ST_IDLE and settled? "
              "If it's in FAULT, that needs clearing first.")
        link.ser.close()
        return
    print("in ST_SYSID.")
    print(HELP)

    f = open(args.out, "w", newline="")
    w = csv.writer(f)
    w.writerow(["host_t", "t_us", "state", "theta", "theta_dot", "wheel_vel",
                "vbat", "v_applied", "action_cmd", "accel_trusted", "flags",
                "mode", "event"])

    tele = Teleop(link, w, args.max)
    t_start = time.perf_counter()
    n = 0
    last_print = 0.0
    missed = 0

    try:
        with KeyPoller() as kp:
            while True:
                obs = link.read_obs()
                if obs is None:
                    missed += 1
                    if missed > 40:
                        print("\ntelemetry lost.")
                        break
                    continue
                missed = 0

                t = time.perf_counter() - t_start

                k = kp.poll()
                if k is not None and not tele.handle(k, t):
                    break

                if obs.state == ST_FAULT and tele.armed:
                    link.send_action(0.0, reset=True)
                    tele.armed = False
                    tele.level = 0.0
                    tele.event = "fault"
                    tele.say("BOARD FAULTED (overspeed/link stall) -- reset sent, press 'r'", t)

                a = tele.action(t)

                w.writerow([f"{t:.6f}", obs.t_us, obs.state,
                            f"{obs.theta:.6f}", f"{obs.theta_dot:.6f}",
                            f"{obs.wheel_vel:.4f}", f"{obs.vbat:.3f}",
                            f"{obs.v_applied:.4f}", f"{a:.4f}",
                            int(obs.accel_trusted), obs.flags,
                            tele.mode, tele.event])
                tele.event = ""
                n += 1

                link.send_action(a, seq=obs.seq)

                if t - last_print > 0.15:
                    last_print = t
                    st = STATE_NAMES[obs.state] if obs.state < len(STATE_NAMES) else "?"
                    note = tele.notice if (t - tele.notice_t) < 2.5 else ""
                    line = (f"  [{st:6s}] th={obs.theta:+6.3f} thd={obs.theta_dot:+7.3f} "
                            f"wheel={obs.wheel_vel:+8.2f} vbat={obs.vbat:5.2f} "
                            f"cmd={a:+.2f}->{obs.v_applied:+5.2f}V {tele.mode:7s} {note}")
                    # pad to wipe any longer previous line -- without this the
                    # tail of a long notice sticks around after it expires
                    print("\r" + line.ljust(140)[:140], end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        link.send_action(0.0, reset=True)
        link.close()
        f.close()
        print(f"\n\ndone. {n} rows -> {args.out}. motor released.")


if __name__ == "__main__":
    main()
