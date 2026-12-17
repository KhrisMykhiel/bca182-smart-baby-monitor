import queue
import re
import sys
import threading
import time
import tkinter as tk

import serial

DEFAULT_PORT = sys.argv[1] if len(sys.argv) > 1 else "COM12"
BAUD = 115200
CRY_TRIGGER = 32
DARK_LUX_THRESHOLD = 25  # Adjust to match your alert_manager.c threshold

# Matches your exact RT-Spark UART telemetry formats (ignores garbled lines safely)
RE_AUDIO = re.compile(
    r"\[AUDIO:(OK|CRY!)\|[^]]*S([\d.]+):Z\d+\]\s+RMS=(\d+)\s+\((-?\d+)dBFS\)"
    r".*?ZCR=(\d+)Hz\s+Band=(\d+)%\s+Score=(\d+)"
)
RE_ENV = re.compile(r"\[ENV:OK\]\s+T=(-?[\d.]+)C\s+RH=(\d+)%")
RE_LIGHT = re.compile(r"\[LIGHT:OK\]\s+(\d+)lux\s+PS=(\d+)")
RE_IMU = re.compile(r"\[IMU:OK\]\s+Acc=(-?\d+),(-?\d+),(-?\d+)mg")
RE_UNIFIED = re.compile(r"\[UNIFIED ALERT:\s*(NORMAL|WARNING|CRITICAL)\]\s*([^(]+?)\s*\(")
RE_BEAT = re.compile(r"Beat\s+#(\d+)\s+\|\s+Free Heap:\s+(\d+)\s*B\s+\|\s+Stack Margin:\s+(\d+)")
RE_CRY_EVENT = re.compile(r"BABY CRY DETECTED!|Baby cry subsided")

COL_BG = "#080c14"
COL_CARD = "#141d2e"
COL_BORDER = "#2c3d59"
COL_TEXT = "#ffffff"
COL_MUTED = "#94a3b8"
COL_OK = "#0f9f5d"
COL_NIGHT = "#1e3a8a"
COL_WARN = "#f59e0b"
COL_CRIT = "#dc2626"
COL_CYAN = "#38bdf8"
COL_BAR_BG = "#1e293b"


class NurseryDashboard:
    def __init__(self, root: tk.Tk, port: str) -> None:
        self.root = root
        self.port = port
        self.msg_q: "queue.Queue[tuple[str, str]]" = queue.Queue()
        self.stop_evt = threading.Event()

        self.state = {
            "level": "NORMAL",
            "summary": "ALL OK",
            "temp": None,
            "rh": None,
            "lux": None,
            "ps": None,
            "ax": 0,
            "ay": 0,
            "az": 950,
            "rms": 0,
            "dbfs": -120,
            "snr": "0.0",
            "zcr": 0,
            "band": 0,
            "score": 0,
            "cry": False,
            "beat": 0,
            "heap": 0,
            "stack": 0,
            "conn": f"Connecting {port}...",
        }
        self.flash_phase = False

        root.title(f"Nursery Monitor — {port} @ {BAUD}")
        root.configure(bg=COL_BG)
        root.geometry("500x580")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        # Top Alert Banner
        self.banner = tk.Frame(root, bg=COL_OK, height=84)
        self.banner.pack(fill="x")
        self.banner.pack_propagate(False)
        self.lbl_title = tk.Label(
            self.banner, text="NURSERY MONITOR", bg=COL_OK, fg=COL_TEXT,
            font=("Consolas", 11, "bold"), anchor="w"
        )
        self.lbl_title.pack(fill="x", padx=16, pady=(12, 0))
        self.lbl_summary = tk.Label(
            self.banner, text="WAITING FOR DATA...", bg=COL_OK, fg=COL_TEXT,
            font=("Consolas", 22, "bold"), anchor="w"
        )
        self.lbl_summary.pack(fill="x", padx=16)

        # 2x2 Sensor Cards
        grid = tk.Frame(root, bg=COL_BG)
        grid.pack(fill="x", padx=12, pady=(12, 6))
        for c in (0, 1):
            grid.columnconfigure(c, weight=1, uniform="cards")

        self.lbl_temp = self._card(grid, 0, 0, "TEMP", "--.-C", COL_TEXT)
        self.lbl_rh = self._card(grid, 0, 1, "HUMIDITY", "--%", COL_CYAN)
        self.lbl_lux, self.lbl_day = self._card_with_badge(grid, 1, 0, "LIGHT", "--LX", "DAY")
        self.lbl_posture, self.lbl_az = self._card_with_badge(grid, 1, 1, "POSTURE", "FLAT", "AZ:---")

        # Cry Detector Card
        cry_card = tk.Frame(root, bg=COL_CARD, highlightbackground=COL_BORDER, highlightthickness=1)
        cry_card.pack(fill="x", padx=12, pady=6)
        top = tk.Frame(cry_card, bg=COL_CARD)
        top.pack(fill="x", padx=12, pady=(10, 4))
        tk.Label(top, text="CRY SCORE:", bg=COL_CARD, fg=COL_MUTED, font=("Consolas", 10, "bold")).pack(side="left")
        self.lbl_score = tk.Label(top, text="  0/100", bg=COL_CARD, fg=COL_OK, font=("Consolas", 11, "bold"))
        self.lbl_score.pack(side="left", padx=8)
        self.hb_dot = tk.Canvas(top, width=12, height=12, bg=COL_CARD, highlightthickness=0)
        self.hb_dot.pack(side="right")
        self.hb_id = self.hb_dot.create_oval(1, 1, 11, 11, fill=COL_CARD, outline="")

        self.bar_w = 448
        self.bar_canvas = tk.Canvas(cry_card, width=self.bar_w, height=28, bg=COL_BAR_BG, highlightthickness=0)
        self.bar_canvas.pack(padx=12, pady=4)
        self.bar_fill = self.bar_canvas.create_rectangle(0, 0, 0, 28, fill=COL_OK, width=0)
        trig_x = int(self.bar_w * CRY_TRIGGER / 100)
        self.bar_canvas.create_rectangle(trig_x - 1, 0, trig_x + 2, 28, fill=COL_TEXT, width=0)

        self.lbl_audio = tk.Label(
            cry_card, text="RMS=0  -120dBFS  SNR=0.0x  ZCR=0Hz  Band=0%",
            bg=COL_CARD, fg=COL_MUTED, font=("Consolas", 9), anchor="w"
        )
        self.lbl_audio.pack(fill="x", padx=12, pady=(2, 10))

        # Event Log
        log_frame = tk.Frame(root, bg=COL_CARD, highlightbackground=COL_BORDER, highlightthickness=1)
        log_frame.pack(fill="both", expand=True, padx=12, pady=6)
        tk.Label(log_frame, text="EVENT LOG", bg=COL_CARD, fg=COL_MUTED, font=("Consolas", 9, "bold"), anchor="w").pack(fill="x", padx=10, pady=(6, 2))
        self.log_box = tk.Text(
            log_frame, height=6, bg="#0c1220", fg="#d1d5db",
            font=("Consolas", 9), bd=0, state="disabled", wrap="word"
        )
        self.log_box.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        # Status Bar
        self.lbl_status = tk.Label(
            root, text=self.state["conn"], bg=COL_BG, fg=COL_MUTED,
            font=("Consolas", 9), anchor="w"
        )
        self.lbl_status.pack(fill="x", padx=14, pady=(0, 8))

        self.reader = threading.Thread(target=self._serial_loop, daemon=True)
        self.reader.start()
        self.root.after(100, self._poll)

    def _card(self, parent, r, c, label, init_val, fg):
        f = tk.Frame(parent, bg=COL_CARD, highlightbackground=COL_BORDER, highlightthickness=1)
        f.grid(row=r, column=c, sticky="nsew", padx=4, pady=4)
        tk.Label(f, text=label, bg=COL_CARD, fg=COL_MUTED, font=("Consolas", 9, "bold"), anchor="w").pack(fill="x", padx=10, pady=(8, 0))
        val = tk.Label(f, text=init_val, bg=COL_CARD, fg=fg, font=("Consolas", 22, "bold"), anchor="w")
        val.pack(fill="x", padx=10, pady=(2, 10))
        return val

    def _card_with_badge(self, parent, r, c, label, init_val, init_badge):
        f = tk.Frame(parent, bg=COL_CARD, highlightbackground=COL_BORDER, highlightthickness=1)
        f.grid(row=r, column=c, sticky="nsew", padx=4, pady=4)
        top = tk.Frame(f, bg=COL_CARD)
        top.pack(fill="x", padx=10, pady=(8, 0))
        tk.Label(top, text=label, bg=COL_CARD, fg=COL_MUTED, font=("Consolas", 9, "bold")).pack(side="left")
        badge = tk.Label(top, text=init_badge, bg=COL_CARD, fg=COL_CYAN, font=("Consolas", 9, "bold"))
        badge.pack(side="right")
        val = tk.Label(f, text=init_val, bg=COL_CARD, fg=COL_TEXT, font=("Consolas", 22, "bold"), anchor="w")
        val.pack(fill="x", padx=10, pady=(2, 10))
        return val, badge

    def _append_log(self, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        self.log_box.configure(state="normal")
        self.log_box.insert("end", f"[{ts}] {msg}\n")
        self.log_box.see("end")
        self.log_box.configure(state="disabled")

    def _serial_loop(self) -> None:
        while not self.stop_evt.is_set():
            try:
                with serial.Serial(self.port, BAUD, timeout=0.5) as ser:
                    self.msg_q.put(("conn", f"Connected: {self.port} @ {BAUD}"))
                    while not self.stop_evt.is_set():
                        raw = ser.readline()
                        if not raw:
                            continue
                        line = raw.decode("utf-8", errors="ignore").strip()
                        if line:
                            self.msg_q.put(("line", line))
            except Exception as exc:
                self.msg_q.put(("conn", f"Waiting for {self.port} ({exc.__class__.__name__})..."))
                self.stop_evt.wait(2.0)

    def _parse_line(self, line: str) -> None:
        s = self.state
        m = RE_AUDIO.search(line)
        if m:
            s["cry"] = (m.group(1) == "CRY!")
            s["snr"] = m.group(2)
            s["rms"] = int(m.group(3))
            s["dbfs"] = int(m.group(4))
            s["zcr"] = int(m.group(5))
            s["band"] = int(m.group(6))
            s["score"] = min(100, int(m.group(7)))
            return

        m = RE_ENV.search(line)
        if m:
            s["temp"] = float(m.group(1))
            s["rh"] = int(m.group(2))
        m = RE_LIGHT.search(line)
        if m:
            s["lux"] = int(m.group(1))
            s["ps"] = int(m.group(2))
        m = RE_IMU.search(line)
        if m:
            s["ax"], s["ay"], s["az"] = int(m.group(1)), int(m.group(2)), int(m.group(3))

        m = RE_UNIFIED.search(line)
        if m:
            s["level"] = m.group(1)
            s["summary"] = m.group(2).strip()
            self._append_log(f"{s['level']}: {s['summary']}")
            return

        if RE_CRY_EVENT.search(line):
            self._append_log(line.strip("> <"))
            return

        m = RE_BEAT.search(line)
        if m:
            s["beat"], s["heap"], s["stack"] = int(m.group(1)), int(m.group(2)), int(m.group(3))

    def _refresh_ui(self) -> None:
        s = self.state
        self.flash_phase = not self.flash_phase
        is_dark = (s["lux"] is not None) and (s["lux"] < DARK_LUX_THRESHOLD)

        # Banner
        bg, fg, title = (COL_NIGHT if is_dark else COL_OK), COL_TEXT, "NURSERY MONITOR"
        if s["level"] == "CRITICAL":
            bg = COL_CRIT if self.flash_phase else COL_TEXT
            fg = COL_TEXT if self.flash_phase else COL_CRIT
            title = "CRITICAL ALERT!"
        elif s["level"] == "WARNING":
            bg, fg, title = COL_WARN, "#000000", "WARNING ALERT"

        self.banner.configure(bg=bg)
        self.lbl_title.configure(bg=bg, fg=fg, text=title)
        self.lbl_summary.configure(bg=bg, fg=fg, text=s["summary"][:20])

        # Cards
        self.lbl_temp.configure(text=f"{s['temp']:.1f}C" if s["temp"] is not None else "--.-C")
        self.lbl_rh.configure(text=f"{s['rh']}%" if s["rh"] is not None else "--%")
        self.lbl_lux.configure(text=f"{s['lux']}LX" if s["lux"] is not None else "--LX")
        self.lbl_day.configure(text="DARK" if is_dark else "DAY", fg=COL_CYAN if is_dark else COL_WARN)

        summary_u = s["summary"].upper()
        if "PRONE" in summary_u or "ROLL" in summary_u:
            posture, pcol = "PRONE!", COL_CRIT
        elif "TILT" in summary_u:
            posture, pcol = "TILT", COL_WARN
        elif "JOLT" in summary_u or "IMPACT" in summary_u:
            posture, pcol = "JOLT!", COL_WARN
        elif s["az"] < -300:
            posture, pcol = "PRONE?", COL_CRIT
        elif abs(s["az"]) < 300:
            posture, pcol = "TILT?", COL_WARN
        else:
            posture, pcol = "FLAT", COL_OK
        self.lbl_posture.configure(text=posture, fg=pcol)
        self.lbl_az.configure(text=f"AZ:{s['az']}", fg=COL_MUTED)

        # Cry score bar
        sc = s["score"]
        bcol = COL_CRIT if sc >= CRY_TRIGGER else (COL_WARN if sc >= 16 else COL_OK)
        tag = " [CRY!]" if s["cry"] else ""
        self.lbl_score.configure(text=f"{sc:3d}/100{tag}", fg=bcol)
        self.bar_canvas.coords(self.bar_fill, 0, 0, int(self.bar_w * sc / 100), 28)
        self.bar_canvas.itemconfig(self.bar_fill, fill=bcol)
        self.hb_dot.itemconfig(self.hb_id, fill=COL_OK if self.flash_phase else COL_CARD)
        self.lbl_audio.configure(
            text=f"RMS={s['rms']}  {s['dbfs']}dBFS  SNR={s['snr']}x  ZCR={s['zcr']}Hz  Band={s['band']}%"
        )

        self.lbl_status.configure(
            text=f"{s['conn']} | Beat #{s['beat']} | Heap {s['heap']}B | Stack {s['stack']}w"
        )

    def _poll(self) -> None:
        while not self.msg_q.empty():
            kind, payload = self.msg_q.get_nowait()
            if kind == "conn":
                self.state["conn"] = payload
                self._append_log(payload)
            else:
                self._parse_line(payload)
        self._refresh_ui()
        if not self.stop_evt.is_set():
            self.root.after(200, self._poll)

    def on_close(self) -> None:
        self.stop_evt.set()
        self.root.destroy()


if __name__ == "__main__":
    app = tk.Tk()
    NurseryDashboard(app, DEFAULT_PORT)
    app.mainloop()