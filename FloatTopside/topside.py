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

COMP_HOLD_DURATION_S = 30            # must match firmware COMP_HOLD_DURATION_S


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
                # Don't surface the socket error that our own stop() triggers (closing the
                # socket makes the blocking recv() raise) — the user asked to disconnect.
                if not self._stop:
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
        self.minsize(1100, 700)

        self._client: FloatClient | None = None
        self._rx_queue: queue.Queue      = queue.Queue()

        # Live telemetry history for chart
        self._live_history: list[tuple[float, float]] = []   # (t_s, depth_m)

        # Competition packet log (all comp_packet dicts from current run)
        self._comp_packets: list[dict] = []

        # Recovered onboard log (log dicts from a get_log dump)
        self._log_samples: list[dict] = []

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

        # Body
        body = ttk.Frame(self)
        body.pack(fill="both", expand=True, padx=8, pady=4)

        # Left sidebar: live telemetry + manual controls + message log
        left = ttk.Frame(body, width=300)
        left.pack(side="left", fill="y", padx=(0, 8))
        left.pack_propagate(False)

        self._build_telemetry(left)
        self._build_manual_controls(left)
        self._build_log(left)

        # Right: notebook with Competition and Test tabs
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)

        self._notebook = ttk.Notebook(right)
        self._notebook.pack(fill="both", expand=True)

        comp_tab = ttk.Frame(self._notebook)
        test_tab = ttk.Frame(self._notebook)
        self._notebook.add(comp_tab, text="  Competition Mode  ")
        self._notebook.add(test_tab, text="  Test Mode  ")

        self._build_competition_tab(comp_tab)
        self._build_test_tab(test_tab)

    def _build_telemetry(self, parent):
        frame = ttk.LabelFrame(parent, text="Live Telemetry", padding=8)
        frame.pack(fill="x", pady=(0, 6))

        self._telem: dict[str, tk.StringVar] = {}
        rows = [
            ("Depth",    "depth_m",       "m"),
            ("Pressure", "pressure_mbar", "mbar"),
            ("Temp",     "temp_c",        "°C"),
            ("Position", "pos_steps",     "steps"),
        ]
        for label, key, unit in rows:
            r = ttk.Frame(frame)
            r.pack(fill="x", pady=1)
            ttk.Label(r, text=f"{label}:", width=10, anchor="w").pack(side="left")
            v = tk.StringVar(value="—")
            self._telem[key] = v
            ttk.Label(r, textvariable=v, width=10, anchor="e",
                      font=("Courier", 12, "bold")).pack(side="left")
            ttk.Label(r, text=f" {unit}", anchor="w", foreground="gray").pack(side="left")

    def _build_manual_controls(self, parent):
        frame = ttk.LabelFrame(parent, text="Manual Controls", padding=8)
        frame.pack(fill="x", pady=(0, 6))

        def row(*pairs):
            r = ttk.Frame(frame)
            r.pack(fill="x", pady=2)
            for label, cmd in pairs:
                ttk.Button(r, text=label, command=cmd, width=12).pack(side="left", padx=2)

        row(("Ping",    lambda: self._send({"cmd": "ping"})),
            ("Status",  lambda: self._send({"cmd": "status"})))
        row(("Extend",  lambda: self._send({"cmd": "extend"})),
            ("Retract", lambda: self._send({"cmd": "retract"})))
        # Zero the depth reference to atmospheric — run on the dock, in air, before launch.
        row(("Tare (air)", lambda: self._send({"cmd": "tare"})),)

        step_r = ttk.Frame(frame)
        step_r.pack(fill="x", pady=2)
        ttk.Label(step_r, text="Steps:").pack(side="left")
        self._step_var = tk.StringVar(value="100")
        ttk.Entry(step_r, textvariable=self._step_var, width=7).pack(side="left", padx=4)
        ttk.Button(step_r, text="▲ Ext",  command=lambda: self._manual_step(+1), width=8).pack(side="left", padx=2)
        ttk.Button(step_r, text="▼ Ret",  command=lambda: self._manual_step(-1), width=8).pack(side="left", padx=2)

    def _build_log(self, parent):
        frame = ttk.LabelFrame(parent, text="Message Log", padding=4)
        frame.pack(fill="both", expand=True)

        self._log = scrolledtext.ScrolledText(
            frame, font=("Courier", 9), state="disabled",
            wrap="word", height=10
        )
        self._log.pack(fill="both", expand=True)
        self._log.tag_config("out",  foreground="#0066cc")
        self._log.tag_config("err",  foreground="#cc0000")
        self._log.tag_config("sys",  foreground="#888888")
        self._log.tag_config("info", foreground="#006600")

    # ── Competition tab ───────────────────────────────────────────────────────

    def _build_competition_tab(self, parent):
        # Top: status row + chart side by side
        top = ttk.Frame(parent)
        top.pack(fill="both", expand=True)

        # Status panel (left of chart)
        status_frame = ttk.LabelFrame(top, text="Run Status", padding=10)
        status_frame.pack(side="left", fill="y", padx=(8, 4), pady=8)

        # Profile indicator
        self._comp_profile_var = tk.StringVar(value="Profile: —")
        ttk.Label(status_frame, textvariable=self._comp_profile_var,
                  font=("", 13, "bold")).pack(anchor="w", pady=(0, 4))

        # State indicator
        self._comp_state_var = tk.StringVar(value="State: —")
        ttk.Label(status_frame, textvariable=self._comp_state_var,
                  font=("Courier", 12)).pack(anchor="w", pady=(0, 8))

        # Hold timer
        self._comp_hold_var = tk.StringVar(value="Hold: —")
        ttk.Label(status_frame, textvariable=self._comp_hold_var,
                  font=("Courier", 12)).pack(anchor="w", pady=(0, 12))

        # Pass/fail grid
        ttk.Label(status_frame, text="Hold Results:", font=("", 10, "bold")).pack(anchor="w")
        pf_grid = ttk.Frame(status_frame)
        pf_grid.pack(anchor="w", pady=(4, 12))

        self._hold_vars: dict[str, tk.StringVar] = {}
        self._hold_lbls: dict[str, ttk.Label]    = {}
        holds = [
            ("p1_bottom",  "P1 Bottom"),
            ("p1_surface", "P1 Surface"),
            ("p2_bottom",  "P2 Bottom"),
            ("p2_surface", "P2 Surface"),
        ]
        for row_idx, (key, label) in enumerate(holds):
            ttk.Label(pf_grid, text=f"{label}:", width=12, anchor="w").grid(
                row=row_idx, column=0, sticky="w", pady=2)
            v = tk.StringVar(value="●")
            lbl = ttk.Label(pf_grid, textvariable=v, font=("Courier", 12, "bold"),
                            foreground="gray", width=4)
            lbl.grid(row=row_idx, column=1, sticky="w", padx=(4, 0))
            self._hold_vars[key] = v
            self._hold_lbls[key] = lbl

        # Fault alert (hidden until fault)
        self._fault_var = tk.StringVar(value="")
        self._fault_lbl = tk.Label(status_frame, textvariable=self._fault_var,
                                   font=("", 10, "bold"), foreground="white",
                                   background="#cc0000", wraplength=200,
                                   justify="left", padx=6, pady=4)
        # Not packed yet — revealed on fault

        # Buttons
        self._btn_start_comp = ttk.Button(status_frame, text="▶  Start Competition",
                                          command=self._start_competition)
        self._btn_start_comp.pack(fill="x", pady=(0, 4))
        ttk.Button(status_frame, text="■  Abort",
                   command=lambda: self._send({"cmd": "abort"})).pack(fill="x")

        # Recovered onboard log (the float buffers the dive profile and dumps it
        # after surfacing — WiFi is dead underwater, so this is the real data).
        ttk.Button(status_frame, text="⬇  Get Log  (after surfacing)",
                   command=self._get_log).pack(fill="x", pady=(12, 0))
        self._log_status_var = tk.StringVar(value="")
        ttk.Label(status_frame, textvariable=self._log_status_var,
                  foreground="gray").pack(anchor="w")

        # Save CSV
        ttk.Button(status_frame, text="💾  Save Packet Log CSV",
                   command=self._save_comp_csv).pack(fill="x", pady=(12, 0))
        ttk.Button(status_frame, text="💾  Save Recovered Log CSV",
                   command=self._save_log_csv).pack(fill="x", pady=(4, 0))

        # Chart (right of status)
        chart_frame = ttk.LabelFrame(top, text="Live Depth", padding=4)
        chart_frame.pack(side="left", fill="both", expand=True, padx=(4, 8), pady=8)
        self._build_chart(chart_frame)

        # Bottom: packet log (full width)
        log_frame = ttk.LabelFrame(parent, text="Packet Log  (1 Hz · judge-reviewable)", padding=4)
        log_frame.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        self._comp_log = scrolledtext.ScrolledText(
            log_frame, font=("Courier", 9), state="disabled",
            wrap="none", height=10
        )
        self._comp_log.pack(fill="both", expand=True)
        self._comp_log.tag_config("in_range",  foreground="#006600")
        self._comp_log.tag_config("out_range", foreground="#cc4400")
        self._comp_log.tag_config("fault_row", foreground="white", background="#cc0000")
        self._comp_log.tag_config("hdr",       foreground="#444444")

        # Header line
        self._comp_log_append(
            f"{'Timestamp':<10}  {'Profile':<7}  {'State':<14}  "
            f"{'Depth(m)':<10}  {'Hold(s)':<8}  In-range",
            tag="hdr"
        )
        self._comp_log_append("─" * 76, tag="hdr")

    def _build_test_tab(self, parent):
        # Parameters panel
        params = ttk.LabelFrame(parent, text="Test Parameters", padding=12)
        params.pack(fill="x", padx=12, pady=12)

        ttk.Label(params, text="Target depth (m):", width=20, anchor="w").grid(
            row=0, column=0, sticky="w", pady=4)
        self._test_depth_var = tk.StringVar(value="1.0")
        ttk.Entry(params, textvariable=self._test_depth_var, width=8,
                  font=("Courier", 12)).grid(row=0, column=1, sticky="w", padx=8)

        ttk.Label(params, text="Hold duration (s):", width=20, anchor="w").grid(
            row=1, column=0, sticky="w", pady=4)
        self._test_hold_var = tk.StringVar(value="10")
        ttk.Entry(params, textvariable=self._test_hold_var, width=8,
                  font=("Courier", 12)).grid(row=1, column=1, sticky="w", padx=8)

        btn_row = ttk.Frame(params)
        btn_row.grid(row=2, column=0, columnspan=2, sticky="w", pady=(8, 0))
        ttk.Button(btn_row, text="▶  Start Test",
                   command=self._start_test).pack(side="left", padx=(0, 8))
        ttk.Button(btn_row, text="■  Abort",
                   command=lambda: self._send({"cmd": "abort"})).pack(side="left")

        # State display
        state_frame = ttk.LabelFrame(parent, text="Test State", padding=8)
        state_frame.pack(fill="x", padx=12, pady=(0, 12))

        self._test_state_var = tk.StringVar(value="—")
        ttk.Label(state_frame, textvariable=self._test_state_var,
                  font=("Courier", 14, "bold")).pack(anchor="w")

        # Chart
        chart_frame = ttk.LabelFrame(parent, text="Live Depth", padding=4)
        chart_frame.pack(fill="both", expand=True, padx=12, pady=(0, 12))

        # Reuse the same chart widget — both tabs share the live depth chart
        # We draw into the same figure; just embed a note here.
        ttk.Label(chart_frame,
                  text="Live depth chart is shared with Competition Mode tab.",
                  foreground="gray").pack(pady=4)

    def _build_chart(self, parent):
        if not HAS_MPL:
            ttk.Label(parent,
                      text="Install matplotlib for the live chart:\n\n  pip install matplotlib\n\nThen restart.",
                      justify="center", foreground="gray").pack(expand=True)
            return

        self._fig = Figure(dpi=96)
        self._ax  = self._fig.add_subplot(111)
        self._ax.set_xlabel("Time (s)")
        self._ax.set_ylabel("Depth (m)")
        self._ax.invert_yaxis()
        self._ax.grid(True, alpha=0.3)
        self._fig.tight_layout(pad=1.5)

        self._canvas = FigureCanvasTkAgg(self._fig, master=parent)
        self._canvas.get_tk_widget().pack(fill="both", expand=True)

        self._live_line, = self._ax.plot([], [], "b-", linewidth=1.5, label="Live")
        self._recovered_line, = self._ax.plot([], [], "r.-", linewidth=1.2,
                                              markersize=3, label="Recovered")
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

    def _start_competition(self):
        # Clear the packet log for a fresh run
        self._comp_packets.clear()
        self._comp_log.config(state="normal")
        self._comp_log.delete("1.0", "end")
        self._comp_log.config(state="disabled")
        self._comp_log_append(
            f"{'Timestamp':<10}  {'Profile':<7}  {'State':<14}  "
            f"{'Depth(m)':<10}  {'Hold(s)':<8}  In-range",
            tag="hdr"
        )
        self._comp_log_append("─" * 76, tag="hdr")

        # Reset pass/fail indicators
        for key in self._hold_vars:
            self._hold_vars[key].set("●")
            self._hold_lbls[key].config(foreground="gray")

        # Hide any previous fault
        self._fault_lbl.pack_forget()
        self._fault_var.set("")

        # Reset comp status labels
        self._comp_profile_var.set("Profile: —")
        self._comp_state_var.set("State: —")
        self._comp_hold_var.set("Hold: —")

        self._send({"cmd": "start_competition"})

    def _start_test(self):
        try:
            depth = float(self._test_depth_var.get())
        except ValueError:
            messagebox.showerror("Invalid Input", "Target depth must be a number (e.g. 1.5)")
            return
        try:
            hold = int(self._test_hold_var.get())
        except ValueError:
            messagebox.showerror("Invalid Input", "Hold duration must be a whole number (e.g. 10)")
            return

        self._test_state_var.set("DESCENDING")
        self._send({"cmd": "start_test", "target_depth_m": depth, "hold_duration_s": hold})

    # ── Queue polling (Tk main thread) ────────────────────────────────────────

    def _poll_queue(self):
        try:
            while True:
                msg = self._rx_queue.get_nowait()
                try:
                    self._handle(msg)
                except Exception as exc:
                    # One bad packet (e.g. a wrong-typed field) must not kill the
                    # poll loop — that would freeze the UI for the rest of the run.
                    self._log_line(f"⚠  Handler error: {exc!r}", tag="err")
        except queue.Empty:
            pass
        finally:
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
            # Coerce to float explicitly: ArduinoJson serializes whole-valued floats
            # without a decimal point (0.0 → "0"), so they arrive as Python ints and would
            # otherwise render as "0" instead of "0.000".
            for key in ("depth_m", "pressure_mbar", "temp_c"):
                if key in msg:
                    try:
                        self._telem[key].set(f"{float(msg[key]):.3f}")
                    except (TypeError, ValueError):
                        self._telem[key].set(str(msg[key]))
            if "pos_steps" in msg:
                self._telem["pos_steps"].set(str(msg["pos_steps"]))

            depth = msg.get("depth_m", 0.0)
            t_s   = msg.get("t_ms", 0) / 1000.0
            self._live_history.append((t_s, depth))
            if len(self._live_history) > PLOT_MAX_POINTS:
                self._live_history.pop(0)
            self._redraw_chart()

        elif t == "status":
            mode = msg.get("mode", "NONE")
            test_state = msg.get("test_state", "")
            if mode == "TEST" and test_state:
                self._test_state_var.set(test_state)
            self._log_line(
                f"← status: {msg.get('msg','')}  "
                f"mode={mode}  pos={msg.get('pos_steps','?')} steps",
                tag="info"
            )

        elif t == "comp_packet":
            self._handle_comp_packet(msg)

        elif t == "comp_status":
            self._handle_comp_status(msg)

        elif t == "test_status":
            self._handle_test_status(msg)

        elif t == "fault":
            self._handle_fault(msg)

        elif t == "log":
            self._handle_log_sample(msg)

        elif t == "log_done":
            self._handle_log_done(msg)

        else:
            # Log anything unrecognised verbatim
            self._log_line(f"← {json.dumps(msg)}")

    def _handle_comp_packet(self, msg: dict):
        self._comp_packets.append(msg)

        profile   = msg.get("profile", 0)
        state     = msg.get("state", "?")
        depth     = msg.get("depth_m", 0.0)
        elapsed   = msg.get("hold_elapsed_s", 0.0)
        in_range  = msg.get("in_range", False)

        ts = time.strftime("%H:%M:%S", time.localtime(time.time()))

        # Update Competition tab live labels when in a hold state
        if state in ("HOLD_BOTTOM", "HOLD_SURFACE"):
            self._comp_hold_var.set(
                f"Hold: {elapsed:.0f} / {COMP_HOLD_DURATION_S} s  "
                f"{'✓' if in_range else '✗'}"
            )

        line = (
            f"{ts:<10}  P{profile:<6}  {state:<14}  "
            f"{depth:>8.3f} m  {elapsed:>6.1f} s  "
            f"{'✓ IN' if in_range else '✗ OUT'}"
        )
        tag = "in_range" if in_range else "out_range"
        self._comp_log_append(line, tag=tag)

    def _handle_comp_status(self, msg: dict):
        profile = msg.get("profile", 0)
        state   = msg.get("state", "?")

        self._comp_profile_var.set(f"Profile: {profile} of 2")
        self._comp_state_var.set(f"State: {state}")

        if state not in ("HOLD_BOTTOM", "HOLD_SURFACE"):
            self._comp_hold_var.set("Hold: —")

        # Update pass/fail indicators
        result_map = {
            "p1_bottom":  msg.get("hold_p1_bottom"),
            "p1_surface": msg.get("hold_p1_surface"),
            "p2_bottom":  msg.get("hold_p2_bottom"),
            "p2_surface": msg.get("hold_p2_surface"),
        }
        for key, result in result_map.items():
            if result == "PASS":
                self._hold_vars[key].set("✓")
                self._hold_lbls[key].config(foreground="#006600")
            elif result == "FAIL":
                self._hold_vars[key].set("✗")
                self._hold_lbls[key].config(foreground="#cc0000")

        if state == "COMPLETE":
            self._comp_profile_var.set("Profile: COMPLETE ✓")
            self._btn_start_comp.config(state="normal")

    def _handle_test_status(self, msg: dict):
        # Firmware pushes this on every test-mode transition (DESCENDING/HOLDING/
        # ASCENDING/COMPLETE/IDLE), so the Test tab reflects live state.
        self._test_state_var.set(msg.get("state", "?"))

    def _handle_fault(self, msg: dict):
        reason  = msg.get("reason", "UNKNOWN")
        t_ms    = msg.get("t_ms", 0)
        depth   = msg.get("depth_m", 0.0)

        fault_text = f"⚠ FAULT: {reason}\nt={t_ms} ms   depth={depth:.3f} m"
        self._fault_var.set(fault_text)
        self._fault_lbl.pack(fill="x", pady=(8, 0))

        ts = time.strftime("%H:%M:%S", time.localtime(time.time()))
        self._comp_log_append(
            f"{ts:<10}  !! FAULT: {reason}  depth={depth:.3f} m  t={t_ms} ms",
            tag="fault_row"
        )
        self._log_line(f"⚠ FAULT: {reason}  depth={depth:.3f} m", tag="err")

        # Disable start button until next explicit start
        self._btn_start_comp.config(state="disabled")

        # Re-enable after brief delay so operator can start fresh
        self.after(3000, lambda: self._btn_start_comp.config(state="normal"))

    # ── Recovered onboard log (get_log dump) ──────────────────────────────────

    def _get_log(self):
        self._log_samples.clear()
        self._log_status_var.set("Requesting log…")
        if hasattr(self, "_recovered_line"):
            self._recovered_line.set_data([], [])
            self._canvas.draw_idle()
        self._send({"cmd": "get_log"})

    def _handle_log_sample(self, msg: dict):
        self._log_samples.append(msg)
        self._log_status_var.set(f"Receiving log… {len(self._log_samples)} samples")

    def _handle_log_done(self, msg: dict):
        count = msg.get("count", len(self._log_samples))
        self._log_status_var.set(
            f"Log received: {len(self._log_samples)} / {count} samples")
        self._log_line(f"⬇  Recovered log: {len(self._log_samples)} samples", tag="info")
        self._draw_recovered()
        if self._log_samples:
            messagebox.showinfo(
                "Log Received",
                f"Recovered {len(self._log_samples)} samples.\n"
                "Use 'Save Recovered Log CSV' to export the depth/pressure profile."
            )

    def _draw_recovered(self):
        if not HAS_MPL or not hasattr(self, "_recovered_line") or not self._log_samples:
            return
        xs = [s.get("t_ms", 0) / 1000.0 for s in self._log_samples]
        ys = [s.get("depth_m", 0.0) for s in self._log_samples]
        self._recovered_line.set_data(xs, ys)
        self._ax.relim()
        self._ax.autoscale_view()
        self._canvas.draw_idle()

    # ── Chart ─────────────────────────────────────────────────────────────────

    def _redraw_chart(self):
        if not HAS_MPL or not hasattr(self, "_live_line") or not self._live_history:
            return
        xs = [p[0] for p in self._live_history]
        ys = [p[1] for p in self._live_history]
        self._live_line.set_data(xs, ys)
        self._ax.relim()
        self._ax.autoscale_view()
        self._canvas.draw_idle()

    # ── Competition packet log ────────────────────────────────────────────────

    def _comp_log_append(self, text: str, tag: str = ""):
        self._comp_log.config(state="normal")
        self._comp_log.insert("end", text + "\n", tag if tag else ())
        self._comp_log.see("end")
        self._comp_log.config(state="disabled")

    # ── Message log ───────────────────────────────────────────────────────────

    def _log_line(self, text: str, tag: str = ""):
        ts = datetime.now().strftime("%H:%M:%S")
        self._log.config(state="normal")
        self._log.insert("end", f"[{ts}] {text}\n", tag if tag else ())
        self._log.see("end")
        self._log.config(state="disabled")

    # ── CSV export ────────────────────────────────────────────────────────────

    def _save_comp_csv(self):
        if not self._comp_packets:
            messagebox.showinfo("No Data", "No competition packet log to save yet.")
            return

        default_name = f"competition_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=default_name,
            title="Save Competition Packet Log"
        )
        if not path:
            return

        try:
            fieldnames = ["t_ms", "profile", "state", "depth_m", "hold_elapsed_s", "in_range"]
            with open(path, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
                writer.writeheader()
                writer.writerows(self._comp_packets)
            self._log_line(f"💾  Saved {len(self._comp_packets)} packets → {path}", tag="info")
        except Exception as exc:
            messagebox.showerror("Save Failed", str(exc))

    def _save_log_csv(self):
        if not self._log_samples:
            messagebox.showinfo(
                "No Data",
                "No recovered log to save yet. Use 'Get Log' after the float surfaces."
            )
            return

        default_name = f"float_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=default_name,
            title="Save Recovered Log"
        )
        if not path:
            return

        try:
            fieldnames = ["company", "idx", "t_ms", "depth_m", "pressure_mbar"]
            with open(path, "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
                writer.writeheader()
                writer.writerows(self._log_samples)
            self._log_line(f"💾  Saved {len(self._log_samples)} log samples → {path}", tag="info")
        except Exception as exc:
            messagebox.showerror("Save Failed", str(exc))


# ── Entry point ───────────────────────────────────────────────────────────────

if __name__ == "__main__":
    app = TopsideApp()
    app.mainloop()
