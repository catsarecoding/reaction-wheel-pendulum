"""
rwp_link.py -- host side of the RWP RL interface, over Bluetooth Classic SPP.

Pairs with rwp_rl_interface.ino. pyserial only (SPP shows up as a COM port
on Windows / /dev/rfcomm* on Linux).

  python rwp_link.py --port COM7 --ping                          # measure RTT FIRST
  python rwp_link.py --port COM7 --watch-vbat                     # calibrate VBAT_CAL_SLOPE, battery only, no USB
  python rwp_link.py --port COM7 --sysid-step 0.3 --duration 2    # open-loop step, no balance needed
  python rwp_link.py --port COM7 --sysid-chirp 0.2 3.0 5 --duration 8
  python rwp_link.py --port COM7 --wifi-ota                       # open the WiFi OTA window, then flash via Arduino IDE / espota.py
  python rwp_link.py --port COM7                                  # lockstep RL loop, zero policy

The RTT number is the thing that decides whether this architecture is
viable at all. Run --ping before you build anything on top of this.

Board must be sitting in ST_IDLE, physically settled, before a --sysid-*
run -- that's what lets the board grant entry to ST_SYSID.
"""

import argparse
import csv
import math
import struct
import time
from dataclasses import dataclass

import serial

# ---------------------------------------------------------------- protocol
TX_FMT = "<BBBBIfffffBB"      # ESP32 -> PC: hdr,hdr,state,seq,t_us,theta,theta_dot,wheel_vel,vbat,v_applied,flags,crc
TX_SIZE = struct.calcsize(TX_FMT)
RX_FMT = "<BBBhBB"            # PC -> ESP32
RX_SIZE = struct.calcsize(RX_FMT)

TX_H0, TX_H1 = 0xAA, 0x55
RX_H0, RX_H1 = 0x5A, 0xA5

# Order/values must match the firmware's `enum State`. Values are FROZEN --
# old CSV logs are full of these numbers. 1/2/3 are retired (the scripted
# kick/pump/catch swing-up, deleted 2026-08-11 when the RL policy took over
# the whole task) and are never reported by current firmware; their slots
# stay reserved rather than being renumbered. Append only.
ST_IDLE, ST_RETIRED_1, ST_RETIRED_2, ST_RETIRED_3, ST_RL, ST_FAULT, ST_SYSID = range(7)
STATE_NAMES = ["IDLE", "(retired)", "(retired)", "(retired)", "RL", "FAULT", "SYSID"]

# Action is normalized [-1, 1] on both ends -- the firmware maps it to volts
# against its OWN dynamic ceiling (g_v_limit_now, tracks battery), not a
# fixed constant. Nothing to mirror here anymore; vbat/v_applied come back
# in every Obs instead so you can see what ceiling was actually in effect.


def crc8(data: bytes) -> int:
    c = 0x00
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


@dataclass
class Obs:
    state: int
    seq: int
    t_us: int
    theta: float
    theta_dot: float
    wheel_vel: float
    vbat: float          # measured pack voltage this tick
    v_applied: float     # volts actually commanded (post dynamic-ceiling clamp) -- for sysID/twin fitting
    flags: int

    @property
    def in_rl(self) -> bool:
        return self.state == ST_RL

    @property
    def accel_trusted(self) -> bool:
        """False when the firmware rejected the accelerometer this tick (total
        |a| wasn't ~1 g, so it wasn't measuring gravity alone) and theta is
        pure gyro integration. Expect this to go False during fast swings --
        it's the filter working, not a fault. But those samples drift instead
        of being absolutely referenced, so don't weight them equally in a fit."""
        return not (self.flags & 0x02)

    @property
    def in_sysid(self) -> bool:
        return self.state == ST_SYSID


class RWPLink:
    def __init__(self, port: str, baud: int = 921600, timeout: float = 0.05):
        # baud is ignored by SPP but pyserial wants it
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self._buf = bytearray()

    def close(self):
        self.send_action(0.0, reset=True)
        self.ser.close()

    def read_obs(self, timeout: float = 0.5):
        """Blocking read of one telemetry packet. Resyncs on header + CRC."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self.ser.read(max(1, self.ser.in_waiting))
            if chunk:
                self._buf.extend(chunk)

            while len(self._buf) >= TX_SIZE:
                if self._buf[0] != TX_H0 or self._buf[1] != TX_H1:
                    self._buf.pop(0)
                    continue
                pkt = bytes(self._buf[:TX_SIZE])
                if crc8(pkt[:-1]) != pkt[-1]:
                    self._buf.pop(0)       # bad packet, slide forward
                    continue
                del self._buf[:TX_SIZE]
                _, _, state, seq, t_us, th, thd, wv, vbat, v_app, flags, _ = struct.unpack(TX_FMT, pkt)
                return Obs(state, seq, t_us, th, thd, wv, vbat, v_app, flags)
        return None

    def send_action(self, action: float, seq: int = 0, reset: bool = False,
                     request_sysid: bool = False, request_ota: bool = False,
                     request_rl: bool = False):
        """action in [-1, 1], mapped on-chip to the board's current dynamic voltage ceiling.
        request_sysid/request_ota/request_rl only do anything from ST_IDLE."""
        a = int(max(-1.0, min(1.0, action)) * 1000)
        flags = ((0x01 if reset else 0x00) | (0x02 if request_sysid else 0x00) |
                 (0x04 if request_ota else 0x00) | (0x08 if request_rl else 0x00))
        body = struct.pack("<BBBhB", RX_H0, RX_H1, seq & 0xFF, a, flags)
        self.ser.write(body + bytes([crc8(body)]))


def ping(link: RWPLink, n: int = 200):
    """Measure telemetry->action->telemetry round trip. The number that matters."""
    rtts = []
    print(f"measuring RTT over {n} ticks...")
    for i in range(n):
        obs = link.read_obs()
        if obs is None:
            print("  no telemetry -- is the board advertising / paired?")
            return
        if i == 0:
            print(f"  vbat reads {obs.vbat:.2f} V -- sanity check this against a multimeter "
                  f"on the pack, it's only as good as VBAT_CAL_SLOPE")
        t0 = time.perf_counter()
        link.send_action(0.0, seq=obs.seq)
        nxt = link.read_obs()
        if nxt is None:
            continue
        rtts.append((time.perf_counter() - t0) * 1000.0)

    if not rtts:
        print("  no round trips completed")
        return
    rtts.sort()
    mean = sum(rtts) / len(rtts)
    p50, p95, p99 = rtts[len(rtts) // 2], rtts[int(len(rtts) * 0.95)], rtts[int(len(rtts) * 0.99)]
    print(f"  mean {mean:6.2f} ms | p50 {p50:6.2f} | p95 {p95:6.2f} | p99 {p99:6.2f} | max {rtts[-1]:6.2f}")
    print(f"  -> sustainable action rate ceiling ~ {1000.0 / p95:.0f} Hz (p95-limited)")
    if p95 > 12.0:
        print("  WARNING: p95 above 12 ms. 100 Hz lockstep is not happening.")
        print("  Consider running the policy on-chip and using Python for training only.")


def watch_vbat(link: RWPLink, hz: float = 2.0):
    """Live vbat readout for calibration -- run this with the board on
    BATTERY ONLY, no USB. Pair each printed value against a multimeter on
    the pack at the same instant. This deliberately doesn't touch
    VBAT_DEBUG_PRINT/USB Serial -- that path measures a different node
    (USB VIN vs. true pack rail) and is what got the last calibration
    wrong. Ctrl-C to stop; doesn't send actions, just reads telemetry, so
    it's safe from ST_IDLE regardless of what state the board is in."""
    print("watching vbat, ctrl-C to stop. multimeter the pack directly, not any board pin.")
    period = 1.0 / hz
    last_print = 0.0
    try:
        while True:
            obs = link.read_obs()
            if obs is None:
                continue
            now = time.monotonic()
            if now - last_print >= period:
                last_print = now
                print(f"  vbat = {obs.vbat:.3f} V   [{STATE_NAMES[obs.state]}]")
    except KeyboardInterrupt:
        print("stopped.")


def request_sysid(link: RWPLink, timeout: float = 3.0) -> bool:
    """Ask the board to enter ST_SYSID. Only succeeds if it's sitting in
    ST_IDLE, physically settled -- that's the whole point, no balance
    required. Keeps replying+re-requesting on every packet until it lands
    or times out (the request flag only means something coming FROM IDLE,
    so if a swing-up is mid-flight this will just time out -- go to IDLE
    first)."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        obs = link.read_obs()
        if obs is None:
            continue
        if obs.in_sysid:
            return True
        link.send_action(0.0, seq=obs.seq, request_sysid=True)
    return False


def run_sysid(link: RWPLink, signal, duration_s: float, csv_path: str):
    """signal(t_elapsed_s) -> normalized action in [-1, 1].
    Open-loop excitation: no balance controller involved anywhere in this
    path. Logs every packet + the action that was sent for it to csv_path,
    for fitting J1/Jw/kvt/friction against real trajectories."""
    if not request_sysid(link):
        print("failed to enter ST_SYSID -- was the board sitting in ST_IDLE?")
        return

    print(f"in ST_SYSID, running signal for {duration_s:.1f}s -> {csv_path}")
    t_start = time.monotonic()
    n_rows = 0
    with open(csv_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_us", "state", "theta", "theta_dot", "wheel_vel", "vbat", "v_applied", "action_cmd"])
        while time.monotonic() - t_start < duration_s:
            obs = link.read_obs()
            if obs is None:
                continue
            t_elapsed = time.monotonic() - t_start
            a = signal(t_elapsed)
            w.writerow([obs.t_us, obs.state, obs.theta, obs.theta_dot,
                        obs.wheel_vel, obs.vbat, obs.v_applied, a])
            n_rows += 1
            link.send_action(a, seq=obs.seq)

    link.send_action(0.0, reset=True)
    print(f"done, {n_rows} rows logged, motor released.")


def step_signal(amplitude: float, start_s: float = 0.2):
    """Zero, then a hold at `amplitude` from start_s onward. Classic step response."""
    def f(t):
        return amplitude if t >= start_s else 0.0
    return f


def chirp_signal(amplitude: float, f0_hz: float, f1_hz: float, duration_s: float):
    """Linear-sweep sine from f0_hz to f1_hz over duration_s -- excites a
    spread of frequencies in one run, useful for the wheel electrical/
    mechanical time constants as well as the pendulum mode."""
    k = (f1_hz - f0_hz) / max(duration_s, 1e-6)
    def f(t):
        phase = 2.0 * math.pi * (f0_hz * t + 0.5 * k * t * t)
        return amplitude * math.sin(phase)
    return f


def request_wifi_ota(link: RWPLink, hold_s: float = 2.0):
    """Ask the board to enter its WiFi OTA window (handleWifiOTA() in the
    firmware). Only honored from ST_IDLE. The moment it accepts, the board
    goes fully quiet on this Bluetooth link -- it's off joining WiFi /
    running ArduinoOTA until either a flash arrives (reboots into it) or
    WIFI_OTA_WAIT_MS (currently 3 min) elapses and it falls back to normal
    BT telemetry with the old firmware untouched. There's no confirmation
    packet for this -- BT is silent either way while the window is open --
    so this just fires the request a few times and gets out of the way.

    Scrapped the raw-byte-over-Bluetooth version of this after real bytes
    went missing mid-transfer on hardware -- Classic SPP doesn't give you
    enough flow control for a large blind stream like a firmware image.
    WiFi OTA is the actual proven tool for this job."""
    print("requesting WiFi OTA window... board must be sitting in ST_IDLE.")
    t0 = time.monotonic()
    while time.monotonic() - t0 < hold_s:
        link.send_action(0.0, seq=0, request_ota=True)   # seq ignored for this path, see pollCommands()
        time.sleep(0.1)
    print("request sent -- board should be joining WiFi now (check your router "
          "or a serial monitor for its IP; hostname is WIFI_OTA_HOSTNAME, 'RWP' "
          "by default). It'll wait a few minutes for a push, then give up and "
          "drop back to Bluetooth-only if nothing arrives.\n"
          "Flash it with either:\n"
          "  - Arduino IDE: Tools > Port > pick the network port for the board, then Upload\n"
          "  - espota.py:   python <arduino-esp32 core>/tools/espota.py "
          "-i <board_ip> -p 3232 -f path/to/firmware.bin")


def policy(obs: Obs) -> float:
    """Replace with your trained RL agent. Returns normalized voltage [-1, 1].

    Note the observation the policy gets: theta is wrapped to [-pi, pi] with
    0 = upright and +-pi = hang, which means it is DISCONTINUOUS exactly
    where episodes start. Feeding raw theta to a network is asking it to
    learn that +3.14 and -3.14 are the same state. Standard fix is to hand
    it (sin theta, cos theta, theta_dot, wheel_vel) instead -- continuous
    everywhere, and it removes the wrap problem before training rather than
    hoping the net figures it out.
    """
    return 0.0


def wait_until_settled(link: RWPLink, timeout: float = 20.0,
                        theta_dot_tol: float = 0.05, hold_s: float = 1.0) -> bool:
    """Block until the arm is hanging still, i.e. a valid episode start.

    There is no reset actuator on this rig -- between episodes the pendulum
    just falls back to hang and rings down on its own. Starting an episode
    while it's still swinging means the policy sees an initial state it can't
    distinguish from one it caused, so episodes stop being independent.

    Settled = |theta_dot| under tolerance continuously for hold_s. theta
    itself is deliberately NOT checked: hang is at +-pi, right on the wrap
    seam, so the value flickers between +3.14 and -3.14 and a naive
    'near pi' test is a coin flip. Angular rate has no such problem.
    """
    deadline = time.monotonic() + timeout
    quiet_since = None
    while time.monotonic() < deadline:
        obs = link.read_obs()
        if obs is None:
            continue
        if abs(obs.theta_dot) < theta_dot_tol:
            if quiet_since is None:
                quiet_since = time.monotonic()
            elif time.monotonic() - quiet_since >= hold_s:
                return True
        else:
            quiet_since = None
        link.send_action(0.0, seq=obs.seq)
    return False


def start_episode(link: RWPLink, timeout: float = 3.0) -> bool:
    """ST_IDLE -> ST_RL. Same pattern as request_sysid: only honored from
    IDLE, so clear any fault (reset=True) before calling this."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        obs = link.read_obs()
        if obs is None:
            continue
        if obs.in_rl:
            return True
        link.send_action(0.0, seq=obs.seq, request_rl=True)
    return False


def run(link: RWPLink):
    """Single episode against the live hardware, zero policy.

    This is a plumbing check, not training. Real training runs against the
    digital twin -- the whole point of the sysID work -- and only the final
    policy comes back here. Anything that learns by driving this loop is
    bottlenecked by the Bluetooth round trip and will collect a few hundred
    samples a minute.
    """
    print("settling (waiting for the arm to hang still)...")
    if not wait_until_settled(link):
        print("never settled -- is it still swinging, or is theta_dot noisy?")
        link.close()
        return

    link.send_action(0.0, reset=True)   # clear any latched fault first
    time.sleep(0.1)
    if not start_episode(link):
        print("board would not enter ST_RL -- was it sitting in ST_IDLE?")
        link.close()
        return

    print("in ST_RL. lockstep loop, ctrl-C to stop.")
    last_state = None
    missed = 0
    try:
        while True:
            obs = link.read_obs()
            if obs is None:
                missed += 1
                if missed > 20:
                    print("telemetry lost")
                    break
                continue
            missed = 0

            if obs.state != last_state:
                print(f"state -> {STATE_NAMES[obs.state]}")
                last_state = obs.state

            if obs.state == ST_FAULT:
                # Firmware latched a fault (wheel overspeed, or the link
                # stalled for >5 ticks). Episode is over and its data is
                # suspect -- don't quietly keep driving.
                print("FAULT -- episode ended by the board. motor is already disabled.")
                break

            # Reply every tick regardless of state: the board's lockstep is
            # waiting on us and counts a missed reply against its timeout.
            a = policy(obs) if obs.in_rl else 0.0
            link.send_action(a, seq=obs.seq)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        print("motor released.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="COM7 or /dev/rfcomm0")
    ap.add_argument("--ping", action="store_true", help="measure RTT and exit")
    ap.add_argument("--sysid-step", type=float, metavar="AMPLITUDE",
                     help="open-loop step excitation, normalized amplitude -1..1, no balance needed")
    ap.add_argument("--sysid-chirp", nargs=3, type=float, metavar=("AMPLITUDE", "F0_HZ", "F1_HZ"),
                     help="open-loop chirp excitation")
    ap.add_argument("--duration", type=float, default=5.0, help="sysid run length, seconds")
    ap.add_argument("--out", default="sysid_log.csv", help="CSV path for sysid runs")
    ap.add_argument("--watch-vbat", action="store_true",
                     help="live vbat readout for calibration -- run on BATTERY ONLY, no USB")
    ap.add_argument("--wifi-ota", action="store_true",
                     help="open the board's WiFi OTA window -- board must be in ST_IDLE, then flash "
                          "via Arduino IDE's network port or espota.py")
    args = ap.parse_args()

    link = RWPLink(args.port)
    if args.ping:
        ping(link)
        link.ser.close()
    elif args.watch_vbat:
        watch_vbat(link)
        link.ser.close()
    elif args.wifi_ota:
        request_wifi_ota(link)
        link.ser.close()
    elif args.sysid_step is not None:
        run_sysid(link, step_signal(args.sysid_step), args.duration, args.out)
        link.ser.close()
    elif args.sysid_chirp is not None:
        amp, f0, f1 = args.sysid_chirp
        run_sysid(link, chirp_signal(amp, f0, f1, args.duration), args.duration, args.out)
        link.ser.close()
    else:
        run(link)
