#!/usr/bin/env python3
"""
topside.py — HPA Float Topside Control
MATE ROV Competition

Usage:
    python3 topside.py

Requirements:
    pip install matplotlib          # for the live depth chart (optional but recommended)

Connect your Mac to the "HPA_Float" WiFi network, then hit Connect.
Default float IP is 192.168.4.1 (standard Arduino WiFi AP gateway).
"""

import tkinter as tk
from tkinter import ttk, scrolledtext, filedialog, messagebox
import socket
import threading
import queue
import json
import time
import csv
from datetime import datetime

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    HAS_MPL = True
except ImportError:
    HAS_MPL = False

# ── Constants ────────────────────────────────────────────────────────────────

DEFAULT_HOST       = "192.168.4.1"   # Arduino WiFi AP default gateway
DEFAULT_PORT       = 8888
RECONNECT_DELAY_S  = 3.0             # seconds between auto-reconnect attempts
POLL_INTERVAL_MS   = 50              # Tk queue poll rate (ms) — 20 Hz is plenty for 1 Hz telemetry
PLOT_MAX_POINTS    = 600             # cap on live chart history


# ── TCP client (background thread) ──────────────────────────────────────────

class FloatClient:
    """
    Runs in a daemon thread. All inbound JSON lines are pushed to rx_queue as
    dicts. System events (connect/disconnect) are pushed as {"_sys": "..."}.
    """

    def __init__(self, host: str, port: int, rx_queue: queue.Queue):
        self.host      = host
        self.port      = port
        self.rx_queue  = rx_queue
        self.connected = False
        self._stop     = False
        self._sock     = None
        self._lock     = threading.Lock()
        self._thread   = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop:
            self.rx_queue.put({"_sys": "connecting"})
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(5.0)
                sock.connect((self.host, self.port))
                sock.settimeout(None)

                with self._lock:
                    self._sock = sock
                self.connected = True
                self.rx_queue.put({"_sys": "connected"})

                buf = ""
                while not self._stop:
                    chunk = sock.recv(2048)
                    if not chunk:
                        break
                    buf += chunk.decode("utf-8", errors="replace")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line:
                            try:
                                self.rx_queue.put(json.loads(line))
                            except json.JSONDecodeError:
                                self.rx_queue.put({"_sys": "bad_json", "raw": line})

            except Exception as exc:
                self.rx_queue.put({"_sys": "error", "msg": str(exc)})
            finally:
                self.connected = False
                with self._lock:
                    if self._sock:
                        try:
                            self._sock.close()
                        except Exception:
                            pass
                        self._sock = None
                if not self._stop:
                    self.rx_queue.put({"_sys": "disconnected"})
                    time.sleep(RECONNECT_DELAY_S)

    def send(self, obj: dict) -> bool:
        with self._lock:
            if not self._sock or not self.connected:
                return False
            try:
                self._sock.sendall((json.dumps(obj) + "\n").encode("utf-8"))
                return True
            except Exception:
                return False

    def stop(self):
        self._stop = True
        with self._lock:
            if self._sock:
                try:
                    self._sock.close()
                except Exception:
                    pass


# ── Main application ─────────────────────────────────────────────────────────

class TopsideApp(tk.Tk):

    def __init__(self):
        super().__init__()
        self.title("HPA Float — Topside Control")
        self.minsize(900, 600)

        self._client: FloatClient | None = None
        self._rx_queue: queue.Queue      = queue.Queue()

        # Telemetry / profile state
        self._live_history: list[tuple[float, float]] = []   # (t_s, depth_m) from telemetry stream
        self._profile_buf:  list[dict]                = []   # samples from current profile_begin/end
        self._last_profile: list[dict]                = []   # last completed profile
        self._last_profile_num: int                   = 0

        self._build_ui()
        self._poll_queue()

    # ── UI construction ──────────────────────────────────────────────────────

    def _build_ui(self):
        # Connection bar
        conn = ttk.LabelFrame(self, text="Connection", padding=6)
        conn.pack(fill="x", padx=8, pady=(8, 4))

        ttk.Label(conn, text="Float IP:").pack(side="left")
        self._ip_var = tk.StringVar(value=DEFAULT_HOST)
        ttk.Entry(conn, textvariable=self._ip_var, width=16).pack(side="left", padx=4)

        ttk.Label(conn, text="Port:").pack(side="left")
        self._port_var = tk.StringVar(value=str(DEFAULT_PORT))
        ttk.Entry(conn, textvariable=self._port_var, width=6).pack(side="left", padx=4)

        self._btn_connect    = ttk.Button(conn, text="Connect",    command=self._connect)
        self._btn_disconnect = ttk.Button(conn, text="Disconnect", command=self._disconnect, state="disabled")
        self._btn_connect.pack(side="left", padx=(8, 2))
        self._btn_disconnect.pack(side="left")

        self._status_var = tk.StringVar(value="● Disconnected")
        self._status_lbl = ttk.Label(conn, textvariable=self._status_var, foreground="red", font=("", 11, "bold"))
        self._status_lbl.pack(side="left", padx=14)

        # Body: left panel + right plot
        body = ttk.Frame(self)
        body.pack(fill="both", expand=True, padx=8, pady=4)

        left = ttk.Frame(body, width=320)
        left.pack(side="left", fill="y", padx=(0, 8))
        left.pack_propagate(False)

        self._build_telemetry(left)
        self._build_commands(left)
        self._build_log(left)

        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)
        self._build_chart(right)

    def _build_telemetry(self, parent):
        frame = ttk.LabelFrame(parent, text="Telemetry", padding=8)
        frame.pack(fill="x", pady=(0, 6))

        self._telem: dict[str, tk.StringVar] = {}
        rows = [
            ("Depth",     "depth_m",       "m"),
            ("Pressure",  "pressure_mbar", "mbar"),
            ("Temp",      "temp_c",        "°C"),
            ("Position",  "pos_steps",     "steps"),
        ]
        for label, key, unit in rows:
            r = ttk.Frame(frame)
            r.pack(fill="x", pady=1)
            ttk.Label(r, text=f"{label}:", width=11, anchor="w").pack(side="left")
            v = tk.StringVar(value="—")
            self._telem[key] = v
            ttk.Label(r, textvariable=v, width=10, anchor="e",
                      font=("Courier", 13, "bold")).pack(side="left")
            ttk.Label(r, text=f" {unit}", anchor="w", foreground="gray").pack(side="left")

        self._profile_lbl_var = tk.StringVar(value="Mission: idle")
        ttk.Label(frame, textvariable=self._profile_lbl_var,
                  foreground="gray").pack(anchor="w", pady=(6, 0))

    def _build_commands(self, parent):
        frame = ttk.LabelFrame(parent, text="Commands", padding=8)
        frame.pack(fill="x", pady=(0, 6))

        def row(*pairs):
            r = ttk.Frame(frame)
            r.pack(fill="x", pady=2)
            for label, cmd in pairs:
                ttk.Button(r, text=label, command=cmd, width=13).pack(side="left", padx=2)

        row(("Ping",    lambda: self._send({"cmd": "ping"})),
            ("Status",  lambda: self._send({"cmd": "status"})))
        row(("Extend",  lambda: self._send({"cmd": "extend"})),
            ("Retract", lambda: self._send({"cmd": "retract"})))

        # Manual step control
        step_r = ttk.Frame(frame)
        step_r.pack(fill="x", pady=2)
        ttk.Label(step_r, text="Steps:").pack(side="left")
        self._step_var = tk.StringVar(value="100")
        ttk.Entry(step_r, textvariable=self._step_var, width=7).pack(side="left", padx=4)
        ttk.Button(step_r, text="▲ Extend",  command=lambda: self._manual_step(+1), width=10).pack(side="left", padx=2)
        ttk.Button(step_r, text="▼ Retract", command=lambda: self._manual_step(-1), width=10).pack(side="left", padx=2)

        row(("▶ Profile 1", lambda: self._send({"cmd": "profile", "num": 1})),
            ("▶ Profile 2", lambda: self._send({"cmd": "profile", "num": 2})))
        row(("■ Abort",     lambda: self._send({"cmd": "abort"})),
            ("⟳ Resend",    lambda: self._send({"cmd": "resend"})))

        # Export button
        ttk.Button(frame, text="💾  Save Last Profile CSV",
                   command=self._save_csv).pack(fill="x", pady=(6, 2))

    def _build_log(self, parent):
        frame = ttk.LabelFrame(parent, text="Message Log", padding=4)
        frame.pack(fill="both", expand=True)

        self._log = scrolledtext.ScrolledText(
            frame, font=("Courier", 9), state="disabled",
            wrap="word", height=12
        )
        self._log.pack(fill="both", expand=True)

        # Tag colours for log entries
        self._log.tag_config("out",  foreground="#0066cc")
        self._log.tag_config("err",  foreground="#cc0000")
        self._log.tag_config("sys",  foreground="#888888")
        self._log.tag_config("info", foreground="#006600")

    def _build_chart(self, parent):
        frame = ttk.LabelFrame(parent, text="Live Depth", padding=4)
        frame.pack(fill="both", expand=True)

        if not HAS_MPL:
            ttk.Label(frame,
                      text="Install matplotlib for the live chart:\n\n  pip install matplotlib\n\nThen restart.",
                      justify="center", foreground="gray").pack(expand=True)
            return

        self._fig = Figure(dpi=96)
        self._ax  = self._fig.add_subplot(111)
        self._ax.set_xlabel("Time (s)")
        self._ax.set_ylabel("Depth (m)")
        self._ax.invert_yaxis()        # deeper = lower on screen — intuitive for a profiler
        self._ax.grid(True, alpha=0.3)
        self._fig.tight_layout(pad=1.5)

        self._canvas = FigureCanvasTkAgg(self._fig, master=frame)
        self._canvas.get_tk_widget().pack(fill="both", expand=True)

        self._live_line, = self._ax.plot([], [], "b-",  linewidth=1.5, label="Live")
        self._ax.legend(loc="upper right", fontsize=8)

    # ── Connection ────────────────────────────────────────────────────────────

    def _connect(self):
        host = self._ip_var.get().strip()
        try:
            port = int(self._port_var.get().strip())
        except ValueError:
            port = DEFAULT_PORT

        if self._client:
            self._client.stop()

        self._rx_queue = queue.Queue()
        self._client   = FloatClient(host, port, self._rx_queue)
        self._btn_connect.config(state="disabled")
        self._btn_disconnect.config(state="normal")

    def _disconnect(self):
        if self._client:
            self._client.stop()
            self._client = None
        self._set_conn_status(False)
        self._btn_connect.config(state="normal")
        self._btn_disconnect.config(state="disabled")

    def _set_conn_status(self, ok: bool, extra: str = ""):
        if ok:
            self._status_var.set(f"● Connected  {extra}".strip())
            self._status_lbl.config(foreground="green")
        else:
            self._status_var.set("● Disconnected")
            self._status_lbl.config(foreground="red")

    # ── Sending ───────────────────────────────────────────────────────────────

    def _send(self, obj: dict):
        if self._client and self._client.send(obj):
            self._log_line(f"→ {json.dumps(obj)}", tag="out")
        else:
            self._log_line("✗  Not connected", tag="err")

    def _manual_step(self, sign: int):
        try:
            n = int(self._step_var.get()) * sign
        except ValueError:
            n = 100 * sign
        self._send({"cmd": "step", "steps": n})

    # ── Queue polling (Tk main thread) ────────────────────────────────────────

    def _poll_queue(self):
        try:
            while True:
                self._handle(self._rx_queue.get_nowait())
        except queue.Empty:
            pass
        self.after(POLL_INTERVAL_MS, self._poll_queue)

    def _handle(self, msg: dict):
        # Internal system events from FloatClient thread
        if "_sys" in msg:
            ev = msg["_sys"]
            if ev == "connecting":
                self._log_line(f"Connecting to {self._ip_var.get()}:{self._port_var.get()} …", tag="sys")
            elif ev == "connected":
                self._set_conn_status(True)
                self._log_line("Connected ✓", tag="info")
            elif ev == "disconnected":
                self._set_conn_status(False)
                self._log_line(f"Disconnected — retrying in {int(RECONNECT_DELAY_S)} s …", tag="sys")
            elif ev == "error":
                self._log_line(f"⚠  {msg.get('msg','')}", tag="err")
            elif ev == "bad_json":
                self._log_line(f"⚠  Bad JSON: {msg.get('raw','')}", tag="err")
            return

        t = msg.get("type", "")

        if t == "telemetry":
            for key in ("depth_m", "pressure_mbar", "temp_c", "pos_steps"):
                if key in msg:
                    v = msg[key]
                    self._telem[key].set(f"{v:.3f}" if isinstance(v, float) else str(v))

            # Append to live history and redraw chart
            depth = msg.get("depth_m", 0.0)
            t_s   = msg.get("t_ms", 0) / 1000.0
            self._live_history.append((t_s, depth))
            if len(self._live_history) > PLOT_MAX_POINTS:
                self._live_history.pop(0)
            self._redraw_chart()

        elif t == "status":
            active = msg.get("profile_active", False)
            count  = msg.get("sample_count", 0)
            self._profile_lbl_var.set(
                f"Mission: {'ACTIVE' if active else 'idle'}  ({count} samples)"
            )
            self._log_line(
                f"← status: {msg.get('msg','')}  "
                f"pos={msg.get('pos_steps','?')} steps",
                tag="info"
            )

        elif t == "profile_begin":
            self._profile_buf = []
            self._last_profile_num = msg.get("profile_num", 0)
            self._log_line(
                f"━━ Profile {self._last_profile_num} incoming "
                f"({msg.get('count', '?')} samples) ━━",
                tag="info"
            )

        elif t == "profile_sample":
            self._profile_buf.append(msg)

        elif t == "profile_end":
            self._last_profile = list(self._profile_buf)
            self._profile_buf  = []
            self._log_line(
                f"━━ Profile {msg.get('profile_num','?')} complete — "
                f"{len(self._last_profile)} samples ━━",
                tag="info"
            )
            self._overlay_profile()
            self._log_profile_summary()

        else:
            # Anything not explicitly handled — log it verbatim
            self._log_line(f"← {json.dumps(msg)}")

    # ── Chart ─────────────────────────────────────────────────────────────────

    def _redraw_chart(self):
        if not HAS_MPL or not self._live_history:
            return
        xs = [p[0] for p in self._live_history]
        ys = [p[1] for p in self._live_history]
        self._live_line.set_data(xs, ys)
        self._ax.relim()
        self._ax.autoscale_view()
        self._canvas.draw_idle()

    def _overlay_profile(self):
        """Draw the completed profile as a dashed red line over the live trace."""
        if not HAS_MPL or not self._last_profile:
            return
        xs = [s.get("t_ms", 0) / 1000.0 for s in self._last_profile]
        ys = [s.get("depth_m", 0.0)      for s in self._last_profile]
        self._ax.plot(xs, ys, "r--", linewidth=1.2, alpha=0.7,
                      label=f"Profile {self._last_profile_num}")
        self._ax.legend(loc="upper right", fontsize=8)
        self._canvas.draw_idle()

    # ── Log ───────────────────────────────────────────────────────────────────

    def _log_line(self, text: str, tag: str = ""):
        ts = datetime.now().strftime("%H:%M:%S")
        self._log.config(state="normal")
        self._log.insert("end", f"[{ts}] {text}\n", tag if tag else ())
        self._log.see("end")
        self._log.config(state="disabled")

    def _log_profile_summary(self):
        if not self._last_profile:
            return
        depths = [s.get("depth_m", 0.0) for s in self._last_profile]
        max_d  = max(depths)
        t0     = self._last_profile[0].get("t_ms", 0)
        t1     = self._last_profile[-1].get("t_ms", 0)
        dur_s  = (t1 - t0) / 1000.0
        self._log_line(
            f"   Max depth: {max_d:.3f} m   Duration: {dur_s:.1f} s   "
            f"Samples: {len(self._last_profile)}",
            tag="info"
        )

    # ── CSV export ────────────────────────────────────────────────────────────

    def _save_csv(self):
        if not self._last_profile:
            messagebox.showinfo("No Data", "No completed profile to save yet.")
            return

        default_name = f"profile_{self._last_profile_num}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=default_name,
            title="Save Profile Data"
        )
        if not path:
            return

        try:
            with open(path, "w", newline="") as f:
                writer = csv.DictWriter(
                    f,
                    fieldnames=["i", "t_ms", "depth_m", "pressure_mbar", "temp_c"],
                    extrasaction="ignore"
                )
                writer.writeheader()
                writer.writerows(self._last_profile)
            self._log_line(f"💾  Saved {len(self._last_profile)} samples → {path}", tag="info")
        except Exception as exc:
            messagebox.showerror("Save Failed", str(exc))


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == "__main__":
    app = TopsideApp()
    app.mainloop()
