#!/usr/bin/env python3
"""
plot_telemetry.py - live plots of the Fraction robot's UDP status log.

HOW TO USE
  1. pip install matplotlib numpy        (once)
  2. Join the robot's WiFi network (Combat-Robot-Motherboard).
  3. python plot_telemetry.py

  Close any other program that is listening on UDP port 4210 first (for example
  the PowerShell one-liner from the sketch), because only one program can own it.
  The first time, Windows may ask whether to let Python through the firewall:
  allow it on private networks, or no packets will arrive.

WHAT IT DOES
  * Reads the "===== STATUS =====" text block the robot sends over UDP (the one
    print_status() builds in the V3 sketch) and plots it, scrolling.
  * Press Space (or click the Pause button) to freeze the plot, and again to
    resume. Data keeps being recorded while frozen, so nothing is lost; Resume
    jumps back to live. The plot never pauses by itself.
  * If packets stop, the plot simply stops advancing and the header says
    "no packets for N s". When they return, the lines continue after a gap.
  * While frozen you can use the toolbar's zoom and pan to inspect the data.
  * Sends a small "hello" to the robot every 2 s so it learns this computer's
    address. Harmless if the robot is not there.

OPTIONS
  --port 4210          UDP port (LOG_PORT in the sketch)
  --robot-ip 192.168.4.1
  --timeout 1.0        seconds of silence that count as a gap (breaks the lines)
  --window 20          seconds of history shown
  --temp-limit 140     draws your ESC temperature limit (degrees C)
  --dark               dark theme
"""

import argparse
import re
import socket
import sys
import threading
import time
import traceback
from array import array
from bisect import bisect_left, bisect_right
from collections import deque

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.transforms as mtransforms
from matplotlib.lines import Line2D
from matplotlib.widgets import Button

NAN = float("nan")

# The three ESCs. A colour belongs to an ESC and is the same in every panel.
ESCS = [("W", "Weapon"), ("L", "Left drive"), ("R", "Right drive")]

THEMES = {
    "light": dict(
        surface="#fcfcfb", ink="#0b0b0b", ink2="#52514e", muted="#898781",
        grid="#e1e0d9", axis="#c3c2b7", critical="#d03b3b",
        series=("#2a78d6", "#eb6834", "#1baf7a"),
        button="#e1e0d9", button_hover="#c3c2b7",
        accent="#2a78d6", accent_hover="#256abf", on_accent="#ffffff"),
    "dark": dict(
        surface="#1a1a19", ink="#f0efec", ink2="#c3c2b7", muted="#898781",
        grid="#2c2c2a", axis="#383835", critical="#d03b3b",
        series=("#3987e5", "#d95926", "#199e70"),
        button="#383835", button_hover="#4a4a46",
        accent="#3987e5", accent_hover="#5598e7", on_accent="#ffffff"),
}

# ----------------------------------------------------------------------------
# Parsing the robot's text block
# ----------------------------------------------------------------------------
# One packet looks like this (see print_status() in the sketch):
#   ===== STATUS =====
#   WiFi AP clients: 1 | UDP log -> port 4210
#   Reset reason: 1
#   RC link: UP
#     RSSI1:-45 dBm  LQ:100%  SNR:10  RFmode:4  TXpower:3     (only when link is up)
#   Throttle  L:0  R:0  W:0
#   ESC R: 0 rpm  35C  16.20V  3.0A        (or "ESC R: no reply"; C/V/A may be missing)
#   Pack: 16.20V  3.0A                     (or "Pack: no voltage data")
NUM = r"(-?(?:\d+(?:\.\d+)?|nan|inf))"
RE_ESC = re.compile(
    r"ESC\s+([RLW]):\s*(?:" + NUM + r"\s*rpm(?:\s+" + NUM + r"C)?(?:\s+" + NUM +
    r"V)?(?:\s+" + NUM + r"A)?|no reply)", re.I)
RE_THR = re.compile(r"Throttle\s+L:\s*(-?\d+)\s+R:\s*(-?\d+)\s+W:\s*(-?\d+)")
RE_PACK = re.compile(r"Pack:\s*" + NUM + r"\s*V\s+" + NUM + r"\s*A", re.I)
RE_LINK = re.compile(r"RSSI1:\s*(-?\d+)\s*dBm\s+LQ:\s*(\d+)%\s+SNR:\s*(-?\d+)")
RE_RC = re.compile(r"RC link:\s*(UP|DOWN)")
RE_CLIENTS = re.compile(r"WiFi AP clients:\s*(\d+)")
RE_RESET = re.compile(r"Reset reason:\s*([^\r\n]+)")

# Names of everything we store, one column each.
MULTI = ["rpm", "thr", "temp"]                 # one series per ESC
SINGLE = ["volts", "amps", "lq", "rssi", "snr"]
FIELDS = [f"{k}_{e}" for k in MULTI for e, _ in ESCS] + SINGLE


def _num(s):
    return NAN if s is None else float(s)


def parse_packet(text):
    """Returns (record, info) for a status packet, or None for anything else.
    record: field name -> float (NaN where the packet had no value).
    info:   latest non-plotted facts (rc link, AP clients, reset reason)."""
    rec = {}
    found = False
    for m in RE_ESC.finditer(text):
        esc = m.group(1).upper()
        rec[f"rpm_{esc}"] = _num(m.group(2))
        rec[f"temp_{esc}"] = _num(m.group(3))
        found = True
    m = RE_THR.search(text)
    if m:
        rec["thr_L"], rec["thr_R"], rec["thr_W"] = (float(x) for x in m.groups())
        found = True
    m = RE_PACK.search(text)
    if m:
        rec["volts"], rec["amps"] = _num(m.group(1)), _num(m.group(2))
        found = True
    m = RE_LINK.search(text)
    if m:
        rec["rssi"], rec["lq"], rec["snr"] = (float(x) for x in m.groups())
        found = True
    if not found:
        return None
    info = {}
    m = RE_RC.search(text)
    if m:
        info["rc"] = m.group(1)
    m = RE_CLIENTS.search(text)
    if m:
        info["clients"] = int(m.group(1))
    m = RE_RESET.search(text)
    if m:
        info["reset"] = m.group(1).strip()
    return rec, info


# ----------------------------------------------------------------------------
# Data store shared by the network thread and the plot
# ----------------------------------------------------------------------------
class Store:
    MAX_POINTS = 150000      # oldest data is dropped past this (about 25 min at 100 packets/s)

    def __init__(self):
        self.lock = threading.Lock()
        self.cols = {name: array("d") for name in ["t"] + FIELDS}
        self.t0 = None            # monotonic time of the first packet
        self.last_t = None        # seconds since t0 of the newest packet
        self.last_rx = None       # monotonic time of the newest packet
        self.rx_times = deque()   # arrival times in the last second, for packets/s
        self.info = {}

    def _append(self, t, rec):
        self.cols["t"].append(t)
        for name in FIELDS:
            self.cols[name].append(rec.get(name, NAN))
        if len(self.cols["t"]) > self.MAX_POINTS:
            for col in self.cols.values():
                del col[:self.MAX_POINTS // 10]

    def add(self, rec, info, now, gap_s):
        with self.lock:
            if self.t0 is None:
                self.t0 = now
            t = now - self.t0
            if self.last_t is not None and t - self.last_t > gap_s:
                # A silent gap: one all-NaN point in the middle breaks every line.
                self._append((self.last_t + t) / 2.0, {})
            self._append(t, rec)
            self.last_t = t
            self.last_rx = now
            self.info.update(info)
            self.rx_times.append(now)
            while self.rx_times and now - self.rx_times[0] > 1.0:
                self.rx_times.popleft()

    def rate(self, now):
        with self.lock:
            while self.rx_times and now - self.rx_times[0] > 1.0:
                self.rx_times.popleft()
            return len(self.rx_times)

    def snapshot(self, left, right):
        """Copies of every column for left <= t <= right (plus one point before)."""
        with self.lock:
            t = self.cols["t"]
            i0 = max(0, bisect_left(t, left) - 1)
            i1 = bisect_right(t, right)
            snap = {name: np.array(col[i0:i1]) for name, col in self.cols.items()}
            info = dict(self.info)
        return snap, info


class Receiver(threading.Thread):
    def __init__(self, store, port, robot_ip, gap_s):
        super().__init__(daemon=True)
        self.store, self.port, self.robot_ip, self.gap_s = store, port, robot_ip, gap_s
        self.stop_flag = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", port))          # OSError if another program owns the port
        self.sock.settimeout(0.25)
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            try:                            # Windows: ignore "port unreachable" notices
                self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
            except OSError:
                pass

    def stop(self):
        self.stop_flag.set()

    def run(self):
        next_hello = 0.0
        while not self.stop_flag.is_set():
            now = time.monotonic()
            if now >= next_hello:
                next_hello = now + 2.0
                try:                        # tells the robot where to send, see TeePrint
                    self.sock.sendto(b"hello", (self.robot_ip, self.port))
                except OSError:
                    pass
            try:
                data, _addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.05)
                continue
            parsed = parse_packet(data.decode("ascii", "replace"))
            if parsed:
                self.store.add(parsed[0], parsed[1], time.monotonic(), self.gap_s)
        self.sock.close()


# ----------------------------------------------------------------------------
# Plotting
# ----------------------------------------------------------------------------
class Panel:
    """One small chart: its lines, the end-of-line value labels, its y-range."""

    def __init__(self, fig, ax, cfg, th, temp_limit):
        self.ax, self.cfg, self.th = ax, cfg, th
        self.multi = cfg["multi"]
        key = cfg["key"]
        self.names = [f"{key}_{e}" for e, _ in ESCS] if self.multi else [key]
        self.letters = [e for e, _ in ESCS] if self.multi else [""]
        colors = list(th["series"]) if self.multi else [th["series"][0]]

        ax.set_autoscale_on(False)
        ax.set_facecolor(th["surface"])
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(th["axis"])
        ax.tick_params(colors=th["muted"], labelsize=8.5, length=3)
        ax.grid(True, color=th["grid"], linewidth=0.6, linestyle="-")
        ax.set_axisbelow(True)
        ax.set_title(cfg["title"], loc="left", fontsize=10, color=th["ink2"], pad=6)

        self.lines = [ax.plot([], [], color=c, linewidth=1.5, solid_joinstyle="round")[0]
                      for c in colors]

        # End labels sit just right of the axes: x in axes units, y in data units.
        self.trans = mtransforms.blended_transform_factory(ax.transAxes, ax.transData)
        label_trans = mtransforms.offset_copy(self.trans, fig=fig, x=9, units="points")
        self.dots = []
        if self.multi:
            for c in colors:
                dot = Line2D([1.014], [0], marker="o", markersize=5.5, color=c,
                             markeredgecolor=th["surface"], markeredgewidth=1.0,
                             linestyle="none", transform=self.trans, clip_on=False)
                ax.add_line(dot)
                self.dots.append(dot)
        self.labels = [ax.text(1.014, 0, "", transform=label_trans, va="center",
                               ha="left", fontsize=8.5, color=th["ink"], clip_on=False)
                       for _ in colors]

        if "limit" in cfg:      # reference line, e.g. the ESC temperature limit
            ax.axhline(temp_limit, color=th["critical"], linewidth=1.2, linestyle=(0, (4, 3)))
            ax.text(0.006, temp_limit, f"limit {temp_limit:g} \u00b0C", va="bottom",
                    ha="left", fontsize=8, color=th["ink2"],
                    transform=mtransforms.blended_transform_factory(ax.transAxes, ax.transData))
            self.hi_floor = temp_limit * 1.12
        else:
            self.hi_floor = None

    def _limits(self, vals):
        cfg = self.cfg
        if "fixed" in cfg:
            return cfg["fixed"]
        min_span = cfg.get("min_span", 1.0)
        if vals.size:
            lo, hi = float(vals.min()), float(vals.max())
        else:
            lo, hi = 0.0, min_span
        if hi - lo < min_span:
            mid = (hi + lo) / 2.0
            lo, hi = mid - min_span / 2.0, mid + min_span / 2.0
        pad = (hi - lo) * 0.10
        lo, hi = lo - pad, hi + pad
        if "floor" in cfg:
            lo = cfg["floor"]
        if self.hi_floor is not None:
            hi = max(hi, self.hi_floor)
        return lo, hi

    def _spread(self, ys):
        """Nudge end labels apart (in pixels) so they never overlap."""
        tr = self.ax.transData
        px = [tr.transform((0, y))[1] for y in ys]
        order = sorted(range(len(ys)), key=lambda i: px[i])
        adj = list(px)
        for a, b in zip(order, order[1:]):
            if adj[b] - adj[a] < 13.0:
                adj[b] = adj[a] + 13.0
        over = adj[order[-1]] - (self.ax.bbox.y1 - 6.0)
        if over > 0:
            adj = [p - over for p in adj]
        inv = tr.inverted()
        return [inv.transform((0, p))[1] for p in adj]

    def update(self, t, snap):
        arrays = [snap[n] for n in self.names]
        for line, y in zip(self.lines, arrays):
            line.set_data(t, y)
        vals = np.concatenate(arrays)
        vals = vals[np.isfinite(vals)]
        lo, hi = self._limits(vals)
        self.ax.set_ylim(lo, hi)

        # End labels: the latest value of each line.
        shown = []                      # (index, y for the label, text, is_stale)
        for i, y in enumerate(arrays):
            finite = np.flatnonzero(np.isfinite(y))
            if finite.size == 0:
                continue
            last_ok = bool(np.isfinite(y[-1]))
            value = y[finite[-1]]
            body = self.cfg["fmt"].format(value) if last_ok else "\u2014"
            text = f"{self.letters[i]} {body}".strip()
            shown.append((i, value, text, not last_ok))
        ys = [s[1] for s in shown]
        adj = self._spread(ys) if (self.multi and len(ys) > 1) else ys
        for i in range(len(self.labels)):
            self.labels[i].set_visible(False)
            if self.dots:
                self.dots[i].set_visible(False)
        for (i, _y, text, stale), y_adj in zip(shown, adj):
            lab = self.labels[i]
            lab.set_visible(True)
            lab.set_text(text)
            lab.set_position((1.014, y_adj))
            lab.set_color(self.th["muted"] if stale else self.th["ink"])
            if self.dots:
                self.dots[i].set_visible(not stale)
                self.dots[i].set_ydata([y_adj])


class Plotter:
    def __init__(self, store, args):
        self.store, self.args = store, args
        self.th = THEMES["dark" if args.dark else "light"]
        th = self.th
        self.paused = False
        self.view_end = None            # right edge of the frozen view, while paused

        plt.rcParams["font.family"] = "sans-serif"
        plt.rcParams["font.sans-serif"] = ["Segoe UI", "Helvetica Neue", "Arial", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = True

        self.fig = plt.figure(figsize=(13, 9), facecolor=th["surface"])
        try:
            self.fig.canvas.manager.set_window_title("Fraction telemetry")
        except Exception:
            pass

        panels = [
            dict(key="rpm", title="Motor speed (RPM)", multi=True, fmt="{:.0f}", floor=0, min_span=500),
            dict(key="thr", title="Throttle command (%)", multi=True, fmt="{:+.0f}", fixed=(-105, 105)),
            dict(key="temp", title="ESC temperature (\u00b0C)", multi=True, fmt="{:.0f}",
                 floor=0, min_span=20, limit=True),
            dict(key="volts", title="Pack voltage (V)", multi=False, fmt="{:.1f}", min_span=2),
            dict(key="amps", title="Pack current (A)", multi=False, fmt="{:.1f}", floor=0, min_span=10),
            dict(key="lq", title="Link quality (%)", multi=False, fmt="{:.0f}", fixed=(0, 105)),
            dict(key="rssi", title="RSSI (dBm)", multi=False, fmt="{:.0f}", min_span=10),
            dict(key="snr", title="SNR (dB)", multi=False, fmt="{:.0f}", min_span=6),
        ]
        gs = self.fig.add_gridspec(4, 2, left=0.06, right=0.915, top=0.835, bottom=0.07,
                                   hspace=0.62, wspace=0.34)
        self.axes, self.panels = [], []
        for n, cfg in enumerate(panels):
            ax = self.fig.add_subplot(gs[n // 2, n % 2], sharex=self.axes[0] if self.axes else None)
            self.axes.append(ax)
            self.panels.append(Panel(self.fig, ax, cfg, th, args.temp_limit))
            if n // 2 < 3:
                ax.tick_params(labelbottom=False)
            else:
                ax.set_xlabel("seconds since the first packet", fontsize=9, color=th["ink2"])

        # Header: state, details, legend, button.
        self.status = self.fig.text(0.06, 0.965, "", fontsize=13, fontweight="bold",
                                    color=th["ink"], va="center", ha="left")
        self.details = self.fig.text(0.06, 0.935, "", fontsize=9.5, color=th["ink2"],
                                     va="center", ha="left")
        handles = [Line2D([0], [0], color=c, linewidth=2) for c in th["series"]]
        self.fig.legend(handles, [f"{e} {name}" for e, name in ESCS], loc="upper left",
                        bbox_to_anchor=(0.052, 0.915), ncol=3, frameon=False, fontsize=9.5,
                        labelcolor=th["ink2"], handlelength=1.6)
        bax = self.fig.add_axes([0.80, 0.935, 0.115, 0.045])
        for spine in bax.spines.values():       # no black outline around the button
            spine.set_visible(False)
        self.btn = Button(bax, "Pause", color=th["button"], hovercolor=th["button_hover"])
        self.btn.label.set_fontsize(11)
        self.btn.label.set_color(th["ink"])
        self.btn.on_clicked(self.toggle)
        self.fig.canvas.mpl_connect("key_press_event",
                                    lambda e: self.toggle() if e.key == " " else None)
        self.timer = self.fig.canvas.new_timer(interval=100)
        self.timer.add_callback(self.tick)

    # ---- pause / resume --------------------------------------------------
    def _style_button(self, resume):
        th, b = self.th, self.btn
        b.label.set_text("Resume" if resume else "Pause")
        b.color = th["accent"] if resume else th["button"]
        b.hovercolor = th["accent_hover"] if resume else th["button_hover"]
        b.label.set_color(th["on_accent"] if resume else th["ink"])
        b.ax.set_facecolor(b.color)

    def pause(self, reason):
        if self.paused or self.store.last_t is None:
            return
        self.paused = True
        self.view_end = self.store.last_t
        self._style_button(True)
        self.draw_data()                # freeze on everything up to the last packet
        self.update_status()
        self.fig.canvas.draw_idle()
        print(f"[{time.strftime('%H:%M:%S')}] paused: {reason}")

    def resume(self):
        self.paused = False
        self.view_end = None
        self._style_button(False)
        self.tick()

    def toggle(self, _event=None):
        if self.paused:
            self.resume()
        else:
            self.pause("paused by user")

    # ---- drawing ---------------------------------------------------------
    def draw_data(self):
        st = self.store
        with st.lock:
            last_t = st.last_t
        if last_t is None:
            return
        right = self.view_end if self.paused else last_t
        left = max(right - self.args.window, 0.0)
        right = max(right, left + 1.0)
        snap, _info = st.snapshot(left, right)
        t = snap["t"]
        if len(t) == 0:
            return
        self.axes[0].set_xlim(left, right)
        for panel in self.panels:
            panel.update(t, snap)

    def update_status(self):
        th, now = self.th, time.monotonic()
        with self.store.lock:
            info = dict(self.store.info)
            have_data = self.store.last_t is not None
        if not have_data:
            head, color = f"WAITING for packets on UDP port {self.args.port}", th["ink2"]
            detail = "Join the robot's WiFi network. If nothing arrives, check the Windows firewall."
        else:
            rate = self.store.rate(now)
            silent = now - self.store.last_rx if self.store.last_rx is not None else 0.0
            stale = silent > self.args.timeout
            if self.paused:
                head, color = "||  PAUSED", th["critical"]
                head += " - press Space or click Resume"
                if stale:
                    head += f"  (no packets for {silent:.0f} s)"
            elif stale:
                head, color = f"LIVE - no packets for {silent:.0f} s", th["critical"]
            else:
                head, color = "LIVE", th["ink"]
            bits = [f"{rate} packets/s",
                    f"RC link {info.get('rc', '?')}",
                    f"AP clients {info.get('clients', '?')}",
                    f"last reset: {info.get('reset', '?')}"]
            detail = "  \u00b7  ".join(bits)
        self.status.set_text(head)
        self.status.set_color(color)
        self.details.set_text(detail)
        self.details.set_color(th["critical"] if "BROWNOUT" in info.get("reset", "") else th["ink2"])

    def tick(self):
        try:
            if self.paused:
                self.update_status()                # keeps the "no packets" note current
                self.fig.canvas.draw_idle()
                return
            self.draw_data()
            self.update_status()
            self.fig.canvas.draw_idle()
        except Exception:
            traceback.print_exc()

    def run(self):
        self.update_status()
        self.timer.start()
        plt.show()


def main():
    ap = argparse.ArgumentParser(description="Live plot of the robot's UDP status log.")
    ap.add_argument("--port", type=int, default=4210, help="UDP port (LOG_PORT in the sketch)")
    ap.add_argument("--robot-ip", default="192.168.4.1", help="robot address, used for the hello")
    ap.add_argument("--timeout", type=float, default=1.0,
                    help="seconds without packets that count as a gap in the lines")
    ap.add_argument("--window", type=float, default=20.0, help="seconds of history shown")
    ap.add_argument("--temp-limit", type=float, default=140.0, help="ESC temperature limit, degrees C")
    ap.add_argument("--dark", action="store_true", help="dark theme")
    args = ap.parse_args()

    store = Store()
    try:
        receiver = Receiver(store, args.port, args.robot_ip, args.timeout)
    except OSError as err:
        sys.exit(f"Could not listen on UDP port {args.port}: {err}\n"
                 "Another program (such as the PowerShell listener) probably owns the port. "
                 "Close it and try again.")
    receiver.start()
    plotter = Plotter(store, args)
    plotter.fig.canvas.mpl_connect("close_event", lambda _e: receiver.stop())
    print(f"Listening on UDP port {args.port}. Join the robot's WiFi network and wait for packets.")
    plotter.run()


if __name__ == "__main__":
    main()
