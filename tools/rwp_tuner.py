#!/usr/bin/env python3
"""
RWP live tuner — talks to RWP_main.ino over Bluetooth SPP (or USB serial).

    py -m pip install pyserial          # tkinter is stdlib on Windows

Windows: pair "RWP_ID04", then Bluetooth settings -> More options -> COM Ports.
You get TWO ports from one pairing. Use the OUTGOING one. Incoming will open
without error and then sit there in complete silence, which wastes an
impressive amount of time before anyone suspects the port.

Linux:   sudo rfcomm bind 0 <MAC> 1   ->  /dev/rfcomm0
macOS:   /dev/cu.RWP_ID04-SPPDev  (classic SPP; iOS is the one that can't)

SPACEBAR IS STOP. Works from any widget, any focus, always.
"""

import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial
import serial.tools.list_ports

BAUD = 115200          # ignored over Bluetooth, required by pyserial anyway
PLOT_SECONDS = 10.0
SEND_THROTTLE = 0.08   # s between slider sends — don't flood a 50 ms link

# (command letter, label, min, max, resolution) — bands mirror the firmware's
# clamps. Anything the slider can produce, the firmware will accept.
GAINS = [
    ("p", "K_THETA   [N·m/rad]",  0.0, 2.0,    0.005),
    ("d", "K_OMEGA   [N·m/(rad/s)]", 0.0, 0.5, 0.001),
    ("k", "K_WHEEL   [N·m/(rad/s)]", 0.0, 0.01, 0.00002),
    ("v", "V_LIMIT   [V]",         0.0, 8.0,   0.1),
]


class Link:
    """Serial in a thread. Reader never blocks the GUI, writer never blocks
    the reader. Both survive the robot being switched off mid-session."""

    def __init__(self):
        self.ser = None
        self.rx = queue.Queue(maxsize=2000)
        self.stop = threading.Event()
        self.thread = None

    def open(self, port):
        self.close()
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.stop.clear()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=1.0)
            self.thread = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def _reader(self):
        buf = b""
        while not self.stop.is_set():
            try:
                buf += self.ser.read(512)
            except Exception as e:
                self.rx.put(("ERR", f"read failed: {e}"))
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", errors="ignore").strip()
                if text:
                    try:
                        self.rx.put_nowait(("LINE", text))
                    except queue.Full:
                        pass   # GUI fell behind; dropping is correct

    def send(self, s):
        if not self.is_open:
            return False
        try:
            self.ser.write((s + "\n").encode())
            return True
        except Exception as e:
            self.rx.put(("ERR", f"write failed: {e}"))
            return False


def parse_telemetry(text):
    """firmware: 'th +0.012  thd +0.003  w   +12.3  u +0.50  V 12.50  850Hz'
    Returns dict or None. Tolerant by design — status lines fall through to
    the log rather than crashing the parser."""
    if not text.startswith("th "):
        return None
    tok = text.replace("Hz", "").split()
    try:
        d = {}
        for i in range(0, len(tok) - 1, 2):
            d[tok[i]] = float(tok[i + 1])
        d["hz"] = float(tok[-1])
        return d
    except (ValueError, IndexError):
        return None


class Tuner(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("RWP tuner")
        self.geometry("980x680")
        self.link = Link()
        self.last_send = {}
        self.hist = []          # (t, theta, u)
        self.t0 = time.perf_counter()
        self.state_txt = "—"

        self._build()
        self.bind_all("<space>", lambda e: self.stop_cmd())
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(30, self.pump)

    # ---------------------------------------------------------------- layout
    def _build(self):
        top = ttk.Frame(self, padding=8)
        top.pack(fill="x")

        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=28)
        self.port_box.pack(side="left", padx=6)
        ttk.Button(top, text="Rescan", command=self.rescan).pack(side="left")
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_conn)
        self.conn_btn.pack(side="left", padx=6)

        self.status = ttk.Label(top, text="disconnected", width=46)
        self.status.pack(side="left", padx=12)

        # Stop is deliberately the biggest thing on the window.
        stop = tk.Button(top, text="STOP  (space)", command=self.stop_cmd,
                         bg="#c0392b", fg="white", font=("TkDefaultFont", 11, "bold"),
                         padx=14, pady=4)
        stop.pack(side="right")
        tk.Button(top, text="ARM", command=lambda: self.send("a"),
                  padx=10, pady=4).pack(side="right", padx=6)

        body = ttk.Frame(self, padding=8)
        body.pack(fill="both", expand=True)

        left = ttk.Frame(body)
        left.pack(side="left", fill="y", padx=(0, 10))

        self.sliders = {}
        self.entries = {}
        for cmd, label, lo, hi, res in GAINS:
            box = ttk.LabelFrame(left, text=label, padding=6)
            box.pack(fill="x", pady=4)
            var = tk.DoubleVar(value=0.0)
            s = tk.Scale(box, from_=lo, to=hi, resolution=res, orient="horizontal",
                         variable=var, length=280, showvalue=False,
                         command=lambda v, c=cmd: self.on_slide(c, v))
            s.pack(fill="x")
            row = ttk.Frame(box)
            row.pack(fill="x")
            e = ttk.Entry(row, width=12)
            e.insert(0, "0.0")
            e.pack(side="left")
            e.bind("<Return>", lambda ev, c=cmd: self.on_entry(c))
            ttk.Label(row, text="  ↵ to set exactly").pack(side="left")
            self.sliders[cmd] = var
            self.entries[cmd] = e

        btns = ttk.Frame(left)
        btns.pack(fill="x", pady=8)
        for txt, c in (("Zero tilt", "o"), ("Save NVS", "W"),
                       ("Load NVS", "L"), ("Query", "?"), ("Clr fault", "c")):
            ttk.Button(btns, text=txt, width=10,
                       command=lambda c=c: self.send(c)).pack(side="left", padx=2)

        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)

        self.canvas = tk.Canvas(right, bg="#111318", height=360,
                                highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)

        self.readout = ttk.Label(right, text="", font=("Consolas", 11))
        self.readout.pack(fill="x", pady=(6, 2))

        self.log = tk.Text(right, height=8, bg="#111318", fg="#c8d0da",
                           insertbackground="#c8d0da", font=("Consolas", 9))
        self.log.pack(fill="both")

        self.rescan()

    # ------------------------------------------------------------ connection
    def rescan(self):
        ports = [f"{p.device}  {p.description}"
                 for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def toggle_conn(self):
        if self.link.is_open:
            self.link.close()
            self.conn_btn.config(text="Connect")
            self.status.config(text="disconnected")
            return
        port = self.port_var.get().split()[0] if self.port_var.get() else ""
        if not port:
            return
        try:
            self.link.open(port)
            self.conn_btn.config(text="Disconnect")
            self.status.config(text=f"open on {port}")
            self.write_log(f"# connected {port}")
            self.send("?")
        except Exception as e:
            self.status.config(text=f"open failed: {e}")

    # --------------------------------------------------------------- sending
    def send(self, s):
        if self.link.send(s):
            self.write_log(f"> {s}")

    def stop_cmd(self):
        """Never throttled, never conditional, never queued."""
        self.link.send("x")
        self.write_log("> x   (STOP)")

    def on_slide(self, cmd, val):
        self.entries[cmd].delete(0, "end")
        self.entries[cmd].insert(0, f"{float(val):g}")
        now = time.perf_counter()
        if now - self.last_send.get(cmd, 0.0) < SEND_THROTTLE:
            return
        self.last_send[cmd] = now
        self.link.send(f"{cmd} {float(val):.6f}")

    def on_entry(self, cmd):
        try:
            v = float(self.entries[cmd].get())
        except ValueError:
            return
        self.sliders[cmd].set(v)
        self.send(f"{cmd} {v:.6f}")

    def write_log(self, text):
        self.log.insert("end", text + "\n")
        self.log.see("end")
        if float(self.log.index("end")) > 400:
            self.log.delete("1.0", "200.0")

    # ------------------------------------------------------------------ pump
    def pump(self):
        drained = 0
        while drained < 400:
            try:
                kind, text = self.link.rx.get_nowait()
            except queue.Empty:
                break
            drained += 1
            if kind == "ERR":
                self.status.config(text=text)
                self.write_log("! " + text)
                continue
            d = parse_telemetry(text)
            if d:
                t = time.perf_counter() - self.t0
                self.hist.append((t, d.get("th", 0.0), d.get("u", 0.0)))
                self.readout.config(
                    text=f"θ {d.get('th', 0):+.4f} rad ({d.get('th', 0) * 57.2958:+6.2f}°)   "
                         f"θ̇ {d.get('thd', 0):+.3f}   wheel {d.get('w', 0):+7.1f} rad/s   "
                         f"u {d.get('u', 0):+.2f} V   pack {d.get('V', 0):.2f} V   "
                         f"loop {d.get('hz', 0):.0f} Hz")
            else:
                self.write_log("  " + text)

        cutoff = (time.perf_counter() - self.t0) - PLOT_SECONDS
        self.hist = [h for h in self.hist if h[0] >= cutoff]
        self.draw()
        self.after(30, self.pump)

    # ------------------------------------------------------------------ plot
    def draw(self):
        c = self.canvas
        c.delete("all")
        w = c.winfo_width() or 600
        h = c.winfo_height() or 360
        mid = h / 2

        c.create_line(0, mid, w, mid, fill="#39404b")
        # ±8.6° torque-limited catch envelope, and the ±25° abort line
        for deg, col in ((8.6, "#3d5a3d"), (25.0, "#5a3d3d")):
            for sign in (1, -1):
                y = mid - sign * (deg / 30.0) * (mid - 10)
                c.create_line(0, y, w, y, fill=col, dash=(3, 4))
        c.create_text(6, 10, anchor="nw", fill="#5d6672",
                      text="θ  ±30° full scale   ·  green ±8.6° catch  ·  red ±25° abort",
                      font=("Consolas", 8))

        if len(self.hist) < 2:
            return
        t_end = self.hist[-1][0]
        t_start = t_end - PLOT_SECONDS

        def x_of(t):
            return (t - t_start) / PLOT_SECONDS * w

        th_pts, u_pts = [], []
        for t, th, u in self.hist:
            x = x_of(t)
            th_pts += [x, mid - max(-1.0, min(1.0, (th * 57.2958) / 30.0)) * (mid - 10)]
            u_pts += [x, mid - max(-1.0, min(1.0, u / 8.0)) * (mid - 10)]
        c.create_line(*u_pts, fill="#c98b2e", width=1)     # commanded volts
        c.create_line(*th_pts, fill="#4da3ff", width=2)    # tilt
        c.create_text(w - 6, 10, anchor="ne", fill="#4da3ff",
                      text="θ", font=("Consolas", 10, "bold"))
        c.create_text(w - 6, 26, anchor="ne", fill="#c98b2e",
                      text="u", font=("Consolas", 10, "bold"))

    def on_close(self):
        try:
            self.link.send("x")     # leave it disarmed, not balancing blind
            time.sleep(0.1)
        except Exception:
            pass
        self.link.close()
        self.destroy()


if __name__ == "__main__":
    Tuner().mainloop()
