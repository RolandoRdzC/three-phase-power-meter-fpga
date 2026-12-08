"""Power Monitor: interfaz de PC para el medidor de potencia (Cyclone IV + MCP3204).

Lee la trama de telemetria de la FPGA (src/Telemetry_TX.vhd) y manda el limite
de potencia (src/Limit_RX.vhd) por el puerto serie a 115200 8N1.

Trama FPGA -> PC, 24 bytes big-endian, una cada ~0.8 s:
    AA 56 | P (W, int32) | V (decimas de V) | I1 (centesimas de A) | I2
          | P_LIMIT (W, uint32) | STATUS | CHECKSUM (suma de los bytes 2..22)
    STATUS: bit0 falla, bit1 rele, bit2 LED_G, bit3 LED_Y, bit4 LED_R

PC -> FPGA: el limite como 4 bytes big-endian, en watts.

La FPGA ya convierte a unidades fisicas con los factores del diseno de la
placa (src/Measurement_Scaler.vhd). Aqui solo hay un ajuste fino opcional
(cV, cI, cP = cV * cI) para corregir lo que el multimetro diga distinto.
"""

import csv
import json
import math
import os
import queue
import random
import sys
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:                     # sin pyserial solo queda el modo demo
    serial = None

APP_NAME = "Power Monitor"
BAUD_RATE = 115200
FRAME_LEN = 24
HEADER = b"\xAA\x56"                    # version 2 de la trama: unidades fisicas
DEMO_PORT = "Demo (sin tarjeta)"
LIMIT_DEFAULT = 1500                    # W, el mismo que trae la FPGA al arrancar
FRAME_TIMEOUT_S = 3.0                   # sin tramas en este tiempo: se avisa

# ---------------------------------------------------------------- estilo
# Lenguaje visual de pantalla de operador (ISA-101, "High Performance HMI"):
# fondo gris neutro, el color se reserva para lo anormal (alarmas) y los
# valores se leen como en un instrumento, no como en un tablero web.
C = {
    "bg": "#D6D5CF", "panel": "#E4E3DD", "well": "#F1F0EB", "edge": "#9A9992",
    "rule": "#BAB9B2", "text": "#1E1E1C", "muted": "#55544F", "dim": "#8A8982",
    "strip": "#2C2C2A", "striptext": "#E6E5DF", "stripdim": "#9B9A94",
    "trend": "#1F3A52", "limit": "#1E1E1C",
    "hi": "#B8232B", "hi_bg": "#F2D5D2", "med": "#C98A12", "med_bg": "#F2E5C6",
    "lamp_off": "#B9B8B1", "lamp_g": "#3C8A4B", "lamp_y": "#E2A70F", "lamp_r": "#C0262D",
    "sel": "#C7D0D6",
}
FONT = "DejaVu Sans"            # se resuelven en pick_fonts() con la raiz ya creada
NUM = "DejaVu Sans"
MONO = "DejaVu Sans Mono"


def pick_fonts(root):
    """Bahnschrift (DIN 1451, viene con Windows 10/11) para texto y cifras."""
    global FONT, NUM, MONO
    from tkinter import font as tkfont
    fams = set(tkfont.families(root))

    def first(*names):
        return next((n for n in names if n in fams), names[-1])

    FONT = first("Bahnschrift", "DejaVu Sans Condensed", "DejaVu Sans")
    NUM = first("Bahnschrift SemiBold", "Bahnschrift", "DejaVu Sans Condensed", "DejaVu Sans")
    MONO = first("Consolas", "DejaVu Sans Mono")


def data_dir():
    if sys.platform.startswith("win"):
        base = os.environ.get("APPDATA", os.path.expanduser("~"))
    else:
        base = os.environ.get("XDG_DATA_HOME", os.path.expanduser("~/.local/share"))
    d = os.path.join(base, "PowerMonitor")
    os.makedirs(d, exist_ok=True)
    return d


# ---------------------------------------------------------------- protocolo
class Frame:
    __slots__ = ("t", "p", "v", "i1", "i2", "limit", "status")

    def __init__(self, t, p_w, v_dv, i1_ca, i2_ca, limit, status):
        self.t = t
        self.p = p_w
        self.v = v_dv / 10
        self.i1 = i1_ca / 100
        self.i2 = i2_ca / 100
        self.limit = limit
        self.status = status

    fault = property(lambda s: bool(s.status & 0x01))
    relay = property(lambda s: bool(s.status & 0x02))
    led_g = property(lambda s: bool(s.status & 0x04))
    led_y = property(lambda s: bool(s.status & 0x08))
    led_r = property(lambda s: bool(s.status & 0x10))


def build_frame(p_w, v_dv, i1_ca, i2_ca, limit, status):
    body = (p_w.to_bytes(4, "big", signed=True) + v_dv.to_bytes(4, "big")
            + i1_ca.to_bytes(4, "big") + i2_ca.to_bytes(4, "big")
            + limit.to_bytes(4, "big") + bytes([status]))
    return HEADER + body + bytes([sum(body) & 0xFF])


class FrameParser:
    """Busca la cabecera y valida el checksum; resincroniza solo si algo se pierde."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            k = self.buf.find(HEADER)
            if k < 0:
                del self.buf[:-1]
                return out
            if k:
                del self.buf[:k]
            if len(self.buf) < FRAME_LEN:
                return out
            f = bytes(self.buf[:FRAME_LEN])
            if sum(f[2:23]) & 0xFF != f[23]:
                self.bad += 1
                del self.buf[:1]
                continue
            del self.buf[:FRAME_LEN]
            g = lambda a: int.from_bytes(f[a:a + 4], "big")
            out.append(Frame(time.time(), int.from_bytes(f[2:6], "big", signed=True),
                             g(6), g(10), g(14), g(18), f[22]))


# ---------------------------------------------------------------- modo demo
class DemoDevice:
    """Imita a la FPGA: mismo calculo de potencia, mismo supervisor y misma trama."""

    def __init__(self):
        self.limit = LIMIT_DEFAULT
        self.fault = False
        self.relay = False
        self.leds = (True, False, False)
        self.rx = bytearray()
        self.out = bytearray()
        self.lock = threading.Lock()
        self.t0 = time.time()
        self.next = time.time()
        self.is_open = True

    # interfaz tipo pyserial
    def write(self, data):
        with self.lock:
            self.rx += data
            while len(self.rx) >= 4:
                self.limit = int.from_bytes(self.rx[:4], "big")
                del self.rx[:4]

    def read(self, n):
        self._tick()
        with self.lock:
            d = bytes(self.out[:n])
            del self.out[:n]
        if not d:
            time.sleep(0.05)
        return d

    @property
    def in_waiting(self):
        self._tick()
        return len(self.out)

    def close(self):
        self.is_open = False

    def press_reset(self):
        self.fault = False

    def _tick(self):
        now = time.time()
        if now < self.next:
            return
        self.next = now + 0.8
        t = now - self.t0
        v = 229 + random.gauss(0, 0.4)          # ZMPT fase-fase (V_AB)
        # motor trifasico (fp 0.85) que sube y baja lento, con picos de vez en cuando
        load = 0.45 + 0.35 * math.sin(t / 9.0) + (0.6 if (t % 47) < 4 else 0)
        i1 = max(0.0, 4.6 * load + random.gauss(0, 0.02))
        i2 = max(0.0, i1 * 0.98 + random.gauss(0, 0.02))
        p = int(round(math.sqrt(3) / 2 * v * (i1 + i2) * 0.85))   # sqrt(3)*V_L*I*fp
        if abs(p) >= self.limit:                # la FPGA compara |P|
            self.fault = True
        self.relay = self.fault
        if self.fault:
            self.leds = (False, False, True)
        elif pu >= self.limit * 7 // 8:
            self.leds = (False, False, True)
        elif pu >= self.limit // 2:
            self.leds = (False, True, False)
        else:
            self.leds = (True, False, False)
        st = (self.fault | self.relay << 1 | self.leds[0] << 2
              | self.leds[1] << 3 | self.leds[2] << 4)
        fr = build_frame(p, int(round(v * 10)), int(round(i1 * 100)), int(round(i2 * 100)), self.limit, st)
        with self.lock:
            self.out += fr


# ---------------------------------------------------------------- ajustes
class Settings:
    """kv, ki y kp son el ajuste fino sobre lo que ya manda la FPGA (1.0 = sin ajuste)."""
    FILE = "ajustes.json"
    KEYS = {"kv": "ajuste_v", "ki": "ajuste_i", "kp": "ajuste_p",
            "window_s": "ventana_s", "last_port": "ultimo_puerto"}

    def __init__(self):
        self.kv = 1.0
        self.ki = 1.0
        self.kp = 1.0
        self.window_s = 120
        self.last_port = ""
        self.load()

    def path(self):
        return os.path.join(data_dir(), self.FILE)

    def load(self):
        try:
            with open(self.path(), encoding="utf-8") as f:
                d = json.load(f)
            for attr, key in self.KEYS.items():
                if key in d:
                    setattr(self, attr, d[key])
        except (OSError, ValueError):
            pass

    def save(self):
        d = {key: getattr(self, attr) for attr, key in self.KEYS.items()}
        try:
            with open(self.path(), "w", encoding="utf-8") as f:
                json.dump(d, f, indent=2)
        except OSError:
            pass

    @property
    def adjusted(self):
        return any(abs(k - 1.0) > 1e-9 for k in (self.kv, self.ki, self.kp))

    # unidades
    def uv(self):
        return "V"

    def ui(self):
        return "A"

    def up(self):
        return "W"


# ---------------------------------------------------------------- historial
class FaultLog:
    FIELDS = ["inicio", "fin", "duracion_s", "p_disparo", "p_pico", "limite",
              "v", "i1", "i2", "unidad_p", "fin_por"]

    def __init__(self):
        self.rows = []
        self.load()

    def path(self):
        return os.path.join(data_dir(), "historial_fallas.csv")

    def load(self):
        try:
            with open(self.path(), newline="", encoding="utf-8") as f:
                self.rows = list(csv.DictReader(f))
        except OSError:
            self.rows = []

    def save(self):
        try:
            with open(self.path(), "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=self.FIELDS)
                w.writeheader()
                w.writerows(self.rows)
        except OSError:
            pass

    def export(self, dest):
        with open(dest, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=self.FIELDS)
            w.writeheader()
            w.writerows(self.rows)


def fmt_num(x, unit):
    if unit == "V":
        return f"{x:.1f}"
    if unit == "A":
        return f"{x:.2f}"
    return f"{x:,.0f}".replace(",", " ")


def fmt_dur(s):
    s = int(round(s))
    if s < 60:
        return f"{s} s"
    if s < 3600:
        return f"{s // 60} min" if s % 60 == 0 else f"{s // 60} min {s % 60:02d} s"
    return f"{s // 3600} h {s % 3600 // 60:02d} min"




def nice_step(span, n=5):
    raw = span / n
    mag = 10 ** math.floor(math.log10(raw)) if raw > 0 else 1
    for m in (1, 2, 2.5, 5, 10):
        if raw <= m * mag:
            return m * mag
    return 10 * mag


# ---------------------------------------------------------------- tendencia
class Trend(tk.Canvas):
    """Registrador: hora real en el eje, ultimo valor marcado en el borde derecho."""
    PAD_L, PAD_R, PAD_T, PAD_B = 58, 74, 26, 26

    def __init__(self, master):
        super().__init__(master, bg=C["well"], highlightthickness=1,
                         highlightbackground=C["edge"])
        self.bind("<Configure>", lambda e: self.draw())
        self.points = []            # (t, p, limit, fault)
        self.window = 120

    def set_data(self, points, window):
        self.points, self.window = points, window
        self.draw()

    def draw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 80 or h < 60:
            return
        x0, x1 = self.PAD_L, w - self.PAD_R
        y0, y1 = self.PAD_T, h - self.PAD_B
        now = time.time()
        t_lo = now - self.window
        pts = [p for p in self.points if p[0] >= t_lo]
        self.create_text(x0, 13, text="Potencia activa, W", anchor="w", fill=C["muted"],
                         font=(FONT, 9))

        top = max([100.0] + [max(p[1], p[2]) for p in pts]) * 1.12
        bot = min([0.0] + [p[1] for p in pts])
        bot = bot * 1.12 if bot < 0 else 0.0
        step = nice_step(top - bot)
        top = math.ceil(top / step) * step
        bot = math.floor(bot / step) * step

        def X(t):
            return x0 + (t - t_lo) / self.window * (x1 - x0)

        def Y(v):
            return y1 - (v - bot) / (top - bot) * (y1 - y0)

        # periodos en falla
        start = None
        for t, p, lim, f in pts + [(now, 0, 0, False)]:
            if f and start is None:
                start = t
            elif not f and start is not None:
                self.create_rectangle(X(start), y0, X(t), y1, fill=C["hi_bg"], outline="")
                start = None

        # rejilla: horizontales punteadas, verticales cada cuarto de ventana con hora real
        v = bot
        while v <= top + step / 2:
            yy = Y(v)
            self.create_line(x0, yy, x1, yy, fill=C["rule"], dash=(1, 3))
            self.create_text(x0 - 6, yy, text=fmt_num(v, "W"), anchor="e", fill=C["muted"],
                             font=(MONO, 8))
            v += step
        for k in range(5):
            xx = x0 + k / 4 * (x1 - x0)
            self.create_line(xx, y0, xx, y1, fill=C["rule"], dash=(1, 3))
            stamp = datetime.fromtimestamp(t_lo + k / 4 * self.window)
            self.create_text(xx, y1 + 13, text=f"{stamp:%H:%M:%S}", fill=C["muted"], font=(MONO, 8))
        self.create_rectangle(x0, y0, x1, y1, outline=C["edge"])

        if len(pts) < 2:
            self.create_text((x0 + x1) / 2, (y0 + y1) / 2, text="sin datos", fill=C["dim"],
                             font=(FONT, 11))
            return

        lim_line, line = [], []
        for t, p, lim, f in pts:
            lim_line += [X(t), Y(lim)]
            line += [X(t), Y(p)]
        self.create_line(*lim_line, fill=C["limit"], dash=(5, 3), width=1)
        self.create_line(*line, fill=C["trend"], width=2)

        # etiquetas en el borde derecho: limite y ultimo valor
        t, p, lim, f = pts[-1]
        self.create_text(x1 + 6, Y(lim), text=f"lím {fmt_num(lim, 'W')}", anchor="w",
                         fill=C["text"], font=(MONO, 8))
        yy = Y(p)
        col = C["hi"] if f else C["trend"]
        self.create_polygon(x1, yy, x1 + 6, yy - 6, x1 + 6, yy + 6, fill=col, outline="")
        self.create_rectangle(x1 + 6, yy - 8, w - 4, yy + 8, fill=col, outline="")
        self.create_text(x1 + 10, yy, text=fmt_num(p, "W"), anchor="w", fill="#FFFFFF",
                         font=(MONO, 8, "bold"))


# ---------------------------------------------------------------- indicador
class Gauge(tk.Canvas):
    """Indicador analogico de aguja sobre escala con zonas (50 %, 87.5 %, 100 %)."""

    def __init__(self, master):
        super().__init__(master, height=58, bg=C["panel"], highlightthickness=0)
        self.bind("<Configure>", lambda e: self.draw())
        self.p = None
        self.limit = None
        self.fault = False

    def set(self, p, limit, fault):
        self.p, self.limit, self.fault = p, limit, fault
        self.draw()

    def draw(self):
        self.delete("all")
        w = self.winfo_width()
        if w < 60:
            return
        x0, x1, yb, hb = 4, w - 8, 16, 12
        lim = self.limit or 0
        full = max(lim * 1.15, (self.p or 0) * 1.05, 1)

        def X(v):
            return x0 + max(0.0, min(v, full)) / full * (x1 - x0)

        self.create_rectangle(x0, yb, x1, yb + hb, fill=C["well"], outline=C["edge"])
        if lim:
            self.create_rectangle(X(lim * 0.5), yb + 1, X(lim * 0.875), yb + hb, fill=C["med_bg"], outline="")
            self.create_rectangle(X(lim * 0.875), yb + 1, X(full), yb + hb, fill=C["hi_bg"], outline="")
            xl = X(lim)
            self.create_line(xl, yb - 4, xl, yb + hb + 4, fill=C["limit"], width=2)
            for frac in (0, 0.25, 0.5, 0.75, 1.0):
                xx = X(lim * frac)
                self.create_line(xx, yb + hb, xx, yb + hb + 4, fill=C["muted"])
                self.create_text(xx, yb + hb + 13, text=fmt_num(lim * frac, "W"), fill=C["muted"],
                                 font=(MONO, 8), anchor="e" if frac == 1.0 else "center" if frac else "w")
        if self.p is not None:
            pp = self.p if self.p >= 0 else full
            xp = X(pp)
            col = C["hi"] if self.fault else C["text"]
            self.create_line(xp, yb - 2, xp, yb + hb, fill=col, width=2)
            self.create_polygon(xp - 6, 3, xp + 6, 3, xp, yb - 2, fill=col, outline="")


# ---------------------------------------------------------------- app
class App:
    def __init__(self, root):
        self.root = root
        pick_fonts(root)
        self.s = Settings()
        self.log = FaultLog()
        self.q = queue.Queue()
        self.dev = None
        self.reader = None
        self.running = False
        self.last = None
        self.last_rx = 0.0
        self.bad_frames = 0
        self.points = deque(maxlen=6000)
        self.cur_fault = None           # registro abierto mientras hay falla
        self.acked = True               # la alarma activa ya se reconocio
        self.blink = False
        self.rec_file = None
        self.rec_writer = None

        root.title("PM1 · Medidor de potencia")
        root.configure(bg=C["bg"])
        # Tk escala las fuentes con el DPI de Windows pero no la geometria.
        f = max(1.0, float(root.tk.call("tk", "scaling")) / (96 / 72))
        w = min(int(1200 * f), root.winfo_screenwidth() - 40)
        h = min(int(800 * f), root.winfo_screenheight() - 80)
        root.geometry(f"{w}x{h}")
        root.minsize(min(int(960 * f), w), min(int(660 * f), h))
        self._style()
        self._build()
        self.refresh_ports()
        self.render_history()
        self.apply_units()
        root.after(100, self.poll)
        root.after(500, self.blink_tick)
        root.after(1000, self.clock_tick)
        root.protocol("WM_DELETE_WINDOW", self.on_close)

    # ------------------------------------------------------------ estilo ttk
    def _style(self):
        st = ttk.Style(self.root)
        st.theme_use("clam")
        st.configure(".", background=C["panel"], foreground=C["text"], fieldbackground=C["well"],
                     bordercolor=C["edge"], lightcolor=C["panel"], darkcolor=C["panel"],
                     troughcolor=C["bg"], font=(FONT, 10))
        st.configure("TButton", background="#D2D1CA", foreground=C["text"], padding=(10, 3),
                     relief="raised", borderwidth=1, lightcolor="#F4F3EE", darkcolor="#8E8D86",
                     focuscolor=C["text"])
        st.map("TButton", background=[("pressed", "#BDBCB5"), ("active", "#DCDBD4"),
                                      ("disabled", C["panel"])],
               foreground=[("disabled", C["dim"])], relief=[("pressed", "sunken")])
        st.configure("Alarm.TButton", background="#D2D1CA")
        st.configure("TCombobox", fieldbackground=C["well"], background="#D2D1CA",
                     foreground=C["text"], arrowcolor=C["text"], padding=2)
        st.map("TCombobox", fieldbackground=[("readonly", C["well"]), ("disabled", C["panel"])],
               foreground=[("disabled", C["dim"])])
        self.root.option_add("*TCombobox*Listbox.background", C["well"])
        self.root.option_add("*TCombobox*Listbox.foreground", C["text"])
        self.root.option_add("*TCombobox*Listbox.selectBackground", C["sel"])
        self.root.option_add("*TCombobox*Listbox.selectForeground", C["text"])
        st.configure("TEntry", fieldbackground=C["well"], foreground=C["text"], padding=3,
                     insertcolor=C["text"])
        st.configure("TCheckbutton", background=C["panel"], foreground=C["text"],
                     indicatorbackground=C["well"])
        st.configure("Treeview", background=C["well"], fieldbackground=C["well"],
                     foreground=C["text"], rowheight=22, borderwidth=1, font=(MONO, 9))
        st.configure("Treeview.Heading", background="#D2D1CA", foreground=C["text"],
                     relief="raised", borderwidth=1, font=(FONT, 9))
        st.map("Treeview", background=[("selected", C["sel"])], foreground=[("selected", C["text"])])
        st.configure("Vertical.TScrollbar", background="#D2D1CA", arrowcolor=C["text"])

    # ------------------------------------------------------------ helpers UI
    def lbl(self, parent, text="", size=10, color=None, bold=False, font=None, **kw):
        fam = font or FONT
        return tk.Label(parent, text=text, bg=kw.pop("bg", parent["bg"]), fg=color or C["text"],
                        font=(fam, size, "bold" if bold else "normal"), **kw)

    def section(self, parent, title, pady=(10, 4)):
        """Titulo de seccion con regla, como en un plano: 'Medición ──────'."""
        row = tk.Frame(parent, bg=parent["bg"])
        row.pack(fill="x", pady=pady)
        self.lbl(row, title, 10, bold=True).pack(side="left")
        rule = tk.Frame(row, bg=C["rule"], height=1)
        rule.pack(side="left", fill="x", expand=True, padx=(8, 0), pady=(2, 0))
        return row

    def sunken(self, parent, **kw):
        return tk.Frame(parent, bg=C["panel"], highlightthickness=1,
                        highlightbackground=C["edge"], **kw)

    # ------------------------------------------------------------ construccion
    def _build(self):
        r = self.root

        # franja de titulo
        strip = tk.Frame(r, bg=C["strip"])
        strip.pack(fill="x")
        self.lbl(strip, "PM1", 11, C["striptext"], bold=True).pack(side="left", padx=(12, 6), pady=4)
        self.lbl(strip, "Medidor de potencia trifásico  ·  Cyclone IV + MCP3204", 10,
                 C["stripdim"]).pack(side="left")
        self.lbl_clock = self.lbl(strip, "", 10, C["striptext"], font=MONO)
        self.lbl_clock.pack(side="right", padx=12)
        self.lbl_link = self.lbl(strip, "fuera de línea", 10, C["stripdim"])
        self.lbl_link.pack(side="right", padx=12)

        # barra de herramientas
        tb = tk.Frame(r, bg=C["panel"], highlightthickness=1, highlightbackground=C["edge"])
        tb.pack(fill="x")
        self.lbl(tb, "Puerto", 10).pack(side="left", padx=(12, 6), pady=6)
        self.cb_port = ttk.Combobox(tb, state="readonly", width=28)
        self.cb_port.pack(side="left")
        ttk.Button(tb, text="Buscar", command=self.refresh_ports).pack(side="left", padx=(6, 0))
        self.btn_conn = ttk.Button(tb, text="Conectar", command=self.toggle_conn, width=12)
        self.btn_conn.pack(side="left", padx=6)
        self.rec_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(tb, text="Registrar a CSV", variable=self.rec_var,
                        command=self.toggle_rec).pack(side="right", padx=12)
        self.win_var = tk.StringVar()
        self.wins = {"1 min": 60, "2 min": 120, "5 min": 300, "15 min": 900, "1 h": 3600}
        cb = ttk.Combobox(tb, state="readonly", width=7, values=list(self.wins), textvariable=self.win_var)
        cb.pack(side="right")
        inv = {v: k for k, v in self.wins.items()}
        self.win_var.set(inv.get(self.s.window_s, "2 min"))
        cb.bind("<<ComboboxSelected>>", lambda e: self.on_window())
        self.lbl(tb, "Ventana", 10).pack(side="right", padx=6)

        # linea de alarma (ISA-18.2): prioridad, hora, etiqueta, descripcion, estado
        al = tk.Frame(r, bg=C["bg"])
        al.pack(fill="x", padx=10, pady=(8, 0))
        self.alarm = tk.Frame(al, bg=C["panel"], highlightthickness=1, highlightbackground=C["edge"])
        self.alarm.pack(fill="x")
        self.alm_box = tk.Label(self.alarm, text="", width=3, bg=C["lamp_off"], fg="#FFFFFF",
                                font=(NUM, 10, "bold"))
        self.alm_box.pack(side="left", fill="y")
        self.alm_text = self.lbl(self.alarm, "Sin alarmas activas", 10, C["muted"], anchor="w")
        self.alm_text.pack(side="left", fill="x", expand=True, padx=10, pady=5)
        self.btn_demo_reset = ttk.Button(self.alarm, text="Simular RESET", command=self.demo_reset)
        self.btn_ack = ttk.Button(self.alarm, text="Reconocer", command=self.ack_alarm)

        # cuerpo: placa frontal a la izquierda, tendencia a la derecha
        body = tk.Frame(r, bg=C["bg"])
        body.pack(fill="both", expand=True, padx=10, pady=8)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        face = self.sunken(body, width=380)
        face.grid(row=0, column=0, sticky="nsw", padx=(0, 8))
        face.grid_propagate(False)
        face.pack_propagate(False)
        inner = tk.Frame(face, bg=C["panel"])
        inner.pack(fill="both", expand=True, padx=12, pady=4)

        self.section(inner, "Medición", pady=(6, 2))
        grid = tk.Frame(inner, bg=C["panel"])
        grid.pack(fill="x")
        grid.columnconfigure(1, weight=1)
        self.vals = {}
        rows = (("p", "PM1.P", "Potencia activa", "W"), ("v", "PM1.V", "Tensión fase A", "V"),
                ("i1", "PM1.I1", "Corriente línea 1", "A"), ("i2", "PM1.I2", "Corriente línea 2", "A"))
        for i, (key, tag, desc, unit) in enumerate(rows):
            self.lbl(grid, tag, 8, C["dim"], font=MONO, anchor="w", width=7).grid(row=i, column=0, sticky="w")
            self.lbl(grid, desc, 10, C["muted"], anchor="w").grid(row=i, column=1, sticky="w")
            val = self.lbl(grid, "----", 20 if key == "p" else 16, font=NUM, anchor="e", width=7)
            val.grid(row=i, column=2, sticky="e")
            self.lbl(grid, unit, 10, C["muted"], width=2, anchor="w").grid(row=i, column=3, sticky="w",
                                                                         padx=(4, 0))
            self.vals[key] = val

        hdr = tk.Frame(inner, bg=C["panel"])
        hdr.pack(fill="x", pady=(6, 0))
        self.lbl(hdr, "Carga respecto al límite", 9, C["muted"]).pack(side="left")
        self.lbl_pct = self.lbl(hdr, "", 9, C["text"], font=MONO)
        self.lbl_pct.pack(side="right")
        self.gauge = Gauge(inner)
        self.gauge.pack(fill="x")

        right = tk.Frame(body, bg=C["bg"])
        right.grid(row=0, column=1, sticky="nsew")

        # salidas de la placa y consigna de limite, en una franja sobre la tendencia
        ctl = self.sunken(right)
        ctl.pack(fill="x", pady=(0, 8))
        ctl.columnconfigure(0, weight=1, uniform="ctl")
        ctl.columnconfigure(1, weight=1, uniform="ctl")
        g1 = tk.Frame(ctl, bg=C["panel"])
        g1.grid(row=0, column=0, sticky="nsew", padx=12, pady=(0, 6))
        g2 = tk.Frame(ctl, bg=C["panel"])
        g2.grid(row=0, column=1, sticky="nsew", padx=12, pady=(0, 6))

        self.section(g1, "Placa", pady=(6, 4))
        lamps = tk.Frame(g1, bg=C["panel"])
        lamps.pack(fill="x")
        self.lamps = {}
        for key, name, col in (("G", "Verde", C["lamp_g"]), ("Y", "Amarillo", C["lamp_y"]),
                               ("R", "Rojo", C["lamp_r"])):
            cv = tk.Canvas(lamps, width=16, height=16, bg=C["panel"], highlightthickness=0)
            cv.pack(side="left")
            oid = cv.create_oval(2, 2, 14, 14, fill=C["lamp_off"], outline=C["edge"])
            self.lbl(lamps, name, 9, C["muted"]).pack(side="left", padx=(3, 12))
            self.lamps[key] = (cv, oid, col)
        self.lbl_relay = self.lbl(g1, "Relé K1: sin dato", 10, C["muted"], anchor="w")
        self.lbl_relay.pack(fill="x", pady=(4, 0))

        self.section(g2, "Límite de potencia", pady=(6, 4))
        sp = tk.Frame(g2, bg=C["panel"])
        sp.pack(fill="x")
        self.lbl(sp, "Consigna", 10).pack(side="left")
        self.ent_lim = ttk.Entry(sp, width=7, justify="right", font=(NUM, 12))
        self.ent_lim.pack(side="left", padx=(8, 4))
        self.ent_lim.bind("<Return>", lambda e: self.send_limit())
        self.lbl_lim_unit = self.lbl(sp, "W", 10, C["muted"])
        self.lbl_lim_unit.pack(side="left")
        self.btn_lim = ttk.Button(sp, text="Aplicar", command=self.send_limit, state="disabled")
        self.btn_lim.pack(side="left", padx=(10, 0))
        self.lbl_lim_fpga = self.lbl(g2, "Activo en la FPGA: sin dato", 9, C["muted"], anchor="w")
        self.lbl_lim_fpga.pack(fill="x", pady=(4, 0))

        self.chart = Trend(right)
        self.chart.pack(fill="both", expand=True)

        # panel inferior con pestañas planas
        bottom = tk.Frame(r, bg=C["bg"], height=200)
        bottom.pack(fill="x", padx=10, pady=(0, 6))
        bottom.pack_propagate(False)
        tabs = tk.Frame(bottom, bg=C["bg"])
        tabs.pack(fill="x")
        self.pages = tk.Frame(bottom, bg=C["panel"], highlightthickness=1, highlightbackground=C["edge"])
        self.pages.pack(fill="both", expand=True)
        self.tab_btns, self.tab_pages = [], []
        for i, name in enumerate(("Registro de alarmas", "Bitácora", "Ajuste fino")):
            b = tk.Label(tabs, text=name, bg=C["bg"], fg=C["muted"], font=(FONT, 10), padx=14, pady=4,
                         cursor="hand2", highlightthickness=1, highlightbackground=C["bg"])
            b.pack(side="left")
            b.bind("<Button-1>", lambda e, k=i: self.select_tab(k))
            pg = tk.Frame(self.pages, bg=C["panel"])
            self.tab_btns.append(b)
            self.tab_pages.append(pg)
        self._build_history(self.tab_pages[0])
        self._build_log(self.tab_pages[1])
        self._build_cal(self.tab_pages[2])
        self.select_tab(0)

        # barra de estado
        sb = tk.Frame(r, bg=C["bg"])
        sb.pack(fill="x", padx=10, pady=(0, 6))
        self.lbl_foot = self.lbl(sb, "", 9, C["muted"], font=MONO)
        self.lbl_foot.pack(side="left")

    def select_tab(self, k):
        for i, (b, pg) in enumerate(zip(self.tab_btns, self.tab_pages)):
            on = i == k
            b.configure(bg=C["panel"] if on else C["bg"], fg=C["text"] if on else C["muted"],
                        highlightbackground=C["edge"] if on else C["bg"])
            if on:
                pg.pack(fill="both", expand=True)
            else:
                pg.pack_forget()

    def _build_history(self, parent):
        hb = tk.Frame(parent, bg=C["panel"])
        hb.pack(fill="x", padx=8, pady=6)
        self.lbl_hist = self.lbl(hb, "", 9, C["muted"])
        self.lbl_hist.pack(side="left")
        ttk.Button(hb, text="Borrar", command=self.clear_history).pack(side="right")
        ttk.Button(hb, text="Exportar CSV", command=self.export_history).pack(side="right", padx=4)
        ttk.Button(hb, text="Abrir carpeta", command=self.open_data_dir).pack(side="right")
        cols = ("n", "inicio", "fin", "dur", "disparo", "pico", "limite", "v", "i1", "i2", "fin_por")
        heads = ("N.º", "Inicio", "Reset", "Duración", "P disparo, W", "P pico, W", "Límite, W",
                 "V", "I1, A", "I2, A", "Terminó por")
        widths = (40, 140, 140, 80, 90, 80, 80, 60, 60, 60, 110)
        tf = tk.Frame(parent, bg=C["panel"])
        tf.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self.tree = ttk.Treeview(tf, columns=cols, show="headings", height=5)
        for c_, h_, w_ in zip(cols, heads, widths):
            self.tree.heading(c_, text=h_)
            self.tree.column(c_, width=w_, minwidth=w_, stretch=True,
                             anchor="w" if c_ in ("inicio", "fin", "fin_por") else "e")
        sbar = ttk.Scrollbar(tf, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=sbar.set)
        self.tree.pack(side="left", fill="both", expand=True)
        sbar.pack(side="right", fill="y")
        self.tree.tag_configure("open", background=C["hi_bg"])

    def _build_log(self, parent):
        self.txt_ev = tk.Text(parent, bg=C["well"], fg=C["text"], font=(MONO, 9), relief="flat",
                              highlightthickness=1, highlightbackground=C["edge"], padx=8, pady=6,
                              state="disabled")
        self.txt_ev.pack(fill="both", expand=True, padx=8, pady=8)
        for tag, col in (("t", C["dim"]), ("ok", "#2F6B3A"), ("warn", "#8A5A00"), ("bad", C["hi"])):
            self.txt_ev.tag_configure(tag, foreground=col)

    def _build_cal(self, parent):
        wrap = tk.Frame(parent, bg=C["panel"])
        wrap.pack(fill="both", expand=True, padx=12, pady=8)
        self.lbl(wrap, "La tarjeta ya mide en V, A y W con los valores de diseño. Si un multímetro o una "
                       "pinza marcan distinto, escribe el valor real y se corrige aquí (solo en esta PC).",
                 9, C["muted"], wraplength=900, justify="left").grid(row=0, column=0, columnspan=8,
                                                                    sticky="w", pady=(0, 8))
        self.cal = {}
        rows = (("kv", "Tensión", "V", "v"), ("ki", "Corriente (I1 e I2)", "A", "i1"))
        for r_, (key, name, unit, src) in enumerate(rows, start=1):
            self.lbl(wrap, name, 10).grid(row=r_, column=0, sticky="w", pady=3)
            self.lbl(wrap, "FPGA:", 9, C["muted"]).grid(row=r_, column=1, sticky="e", padx=(16, 4))
            now = self.lbl(wrap, "sin dato", 10, font=MONO, width=10, anchor="w")
            now.grid(row=r_, column=2, sticky="w")
            self.lbl(wrap, f"real, {unit}:", 9, C["muted"]).grid(row=r_, column=3, sticky="e", padx=(16, 4))
            ent = ttk.Entry(wrap, width=9, justify="right")
            ent.grid(row=r_, column=4, sticky="w")
            ttk.Button(wrap, text="Ajustar", command=lambda k=key, s=src, e=ent: self.calibrate(k, s, e)).grid(
                row=r_, column=5, padx=8)
            self.cal[key] = now
        fr = tk.Frame(wrap, bg=C["panel"])
        fr.grid(row=3, column=0, columnspan=8, sticky="w", pady=(10, 0))
        self.k_entries = {}
        for key, name in (("kv", "cV"), ("ki", "cI"), ("kp", "cP")):
            self.lbl(fr, name, 9, C["muted"], font=MONO).pack(side="left", padx=(0, 4))
            e = ttk.Entry(fr, width=8, justify="right")
            e.pack(side="left", padx=(0, 14))
            self.k_entries[key] = e
        ttk.Button(fr, text="Guardar", command=self.save_k).pack(side="left")
        ttk.Button(fr, text="cP = cV·cI", command=self.kp_from_vi).pack(side="left", padx=4)
        ttk.Button(fr, text="Sin ajuste", command=self.uncalibrate).pack(side="left")
        self.lbl(wrap, "1.0 = sin ajuste. La LCD y la protección de la tarjeta usan siempre los valores "
                       "de diseño. Con un aparato monofásico en I1 la potencia sale 1.5·V·I porque la "
                       "FPGA calcula para carga trifásica.",
                 9, C["dim"], wraplength=900, justify="left").grid(row=4, column=0, columnspan=8,
                                                                  sticky="w", pady=(8, 0))
        self.fill_k()

    # ------------------------------------------------------------ conexion
    def refresh_ports(self):
        ports = []
        if serial is not None:
            for p in serial.tools.list_ports.comports():
                desc = p.description if p.description and p.description != "n/a" else ""
                ports.append(f"{p.device} — {desc}" if desc else p.device)
        ports.append(DEMO_PORT)
        self.cb_port["values"] = ports
        pick = next((p for p in ports if self.s.last_port and p.startswith(self.s.last_port)), ports[0])
        self.cb_port.set(pick)

    def toggle_conn(self):
        if self.running:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        sel = self.cb_port.get()
        try:
            if sel == DEMO_PORT:
                self.dev = DemoDevice()
                name = "demo"
            else:
                dev = sel.split(" — ")[0]
                self.dev = serial.Serial(dev, BAUD_RATE, timeout=0.2)
                name = dev
                self.s.last_port = dev
                self.s.save()
        except Exception as e:      # noqa: BLE001 - se muestra al usuario
            messagebox.showerror("PM1", f"No se pudo abrir {sel}.\n\n{e}")
            self.event(f"No se pudo abrir {sel}: {e}", "bad")
            return
        self.port_name = name
        self.running = True
        self.last_rx = time.time()
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.btn_conn.configure(text="Desconectar")
        self.btn_lim.configure(state="normal")
        self.cb_port.configure(state="disabled")
        self.set_conn(f"{name} · esperando datos", C["striptext"])
        self.event(f"Conectado a {name}" + (" (datos simulados)" if name == "demo" else ""), "ok")

    def disconnect(self, why=None):
        self.running = False
        try:
            if self.dev:
                self.dev.close()
        except Exception:           # noqa: BLE001
            pass
        self.dev = None
        if self.cur_fault:
            self.close_fault("desconexión")
        self.btn_conn.configure(text="Conectar")
        self.btn_lim.configure(state="disabled")
        self.cb_port.configure(state="readonly")
        self.set_conn("fuera de línea", C["stripdim"])
        self.event(why or "Desconectado", "bad" if why else None)
        self.last = None
        self.update_view()

    def set_conn(self, text, color):
        self.lbl_link.configure(text=text, fg=color)

    def read_loop(self):
        parser = FrameParser()
        dev = self.dev
        while self.running and dev is self.dev:
            try:
                data = dev.read(max(1, dev.in_waiting))
            except Exception as e:  # noqa: BLE001
                self.q.put(("error", str(e)))
                return
            if data:
                for f in parser.feed(data):
                    self.q.put(("frame", f))
                if parser.bad:
                    self.q.put(("bad", parser.bad))
                    parser.bad = 0

    # ------------------------------------------------------------ bucle UI
    def poll(self):
        try:
            while True:
                kind, val = self.q.get_nowait()
                if kind == "frame":
                    self.on_frame(val)
                elif kind == "bad":
                    self.bad_frames += val
                    self.event(f"{val} trama(s) con checksum malo descartada(s)", "warn")
                elif kind == "error":
                    self.disconnect(f"Se perdió el puerto: {val}")
        except queue.Empty:
            pass
        if self.running:
            silent = time.time() - self.last_rx
            if silent > FRAME_TIMEOUT_S:
                self.set_conn(f"{self.port_name} · sin datos hace {silent:.0f} s", "#F0A8A3")
        self.root.after(100, self.poll)

    def clock_tick(self):
        self.lbl_clock.configure(text=f"{datetime.now():%Y-%m-%d  %H:%M:%S}")
        self.root.after(1000, self.clock_tick)

    def on_frame(self, f):
        prev = self.last
        self.last = f
        self.last_rx = f.t
        self.set_conn(f"{self.port_name} · en línea", C["striptext"])
        self.points.append((f.t, f.p * self.s.kp, f.limit * self.s.kp, f.fault))
        self.track_fault(prev, f)
        if prev is None or prev.limit != f.limit:
            self.event(f"Límite activo en la FPGA: {fmt_num(f.limit * self.s.kp, 'W')} W")
        if self.rec_writer:
            self.rec_writer.writerow([datetime.fromtimestamp(f.t).isoformat(timespec="seconds"),
                                      f"{f.v * self.s.kv:.1f}", f"{f.i1 * self.s.ki:.2f}",
                                      f"{f.i2 * self.s.ki:.2f}", f"{f.p * self.s.kp:.0f}",
                                      f"{f.limit * self.s.kp:.0f}", int(f.fault)])
        self.update_view()

    # ------------------------------------------------------------ fallas
    def track_fault(self, prev, f):
        was = prev.fault if prev else False
        if f.fault and not was:
            self.cur_fault = {
                "t0": f.t, "p_disparo": f.p, "p_pico": f.p, "limite": f.limit,
                "v": f.v, "i1": f.i1, "i2": f.i2,
            }
            self.acked = False
            self.event(f"ALARMA PM1.P sobrepotencia: {fmt_num(f.p * self.s.kp, 'W')} W, "
                       f"límite {fmt_num(f.limit * self.s.kp, 'W')} W", "bad")
            self.render_history()
            self.bell()
        elif f.fault and self.cur_fault:
            self.cur_fault["p_pico"] = max(self.cur_fault["p_pico"], f.p)
        elif was and not f.fault and self.cur_fault:
            self.close_fault("RESET")

    def close_fault(self, why):
        cf = self.cur_fault
        self.cur_fault = None
        self.acked = True
        t1 = time.time()
        k = self.s
        row = {
            "inicio": datetime.fromtimestamp(cf["t0"]).strftime("%Y-%m-%d %H:%M:%S"),
            "fin": datetime.fromtimestamp(t1).strftime("%Y-%m-%d %H:%M:%S"),
            "duracion_s": f"{t1 - cf['t0']:.1f}",
            "p_disparo": fmt_num(cf["p_disparo"] * k.kp, "W"),
            "p_pico": fmt_num(cf["p_pico"] * k.kp, "W"),
            "limite": fmt_num(cf["limite"] * k.kp, "W"),
            "v": fmt_num(cf["v"] * k.kv, "V"),
            "i1": fmt_num(cf["i1"] * k.ki, "A"),
            "i2": fmt_num(cf["i2"] * k.ki, "A"),
            "unidad_p": "W",
            "fin_por": why,
        }
        self.log.rows.append(row)
        self.log.save()
        self.event(f"Alarma PM1.P normalizada por {why} tras {fmt_dur(t1 - cf['t0'])}",
                   "ok" if why == "RESET" else "warn")
        self.render_history()

    def ack_alarm(self):
        if self.cur_fault and not self.acked:
            self.acked = True
            self.event("Alarma PM1.P reconocida")
            self.update_alarm()

    def render_history(self):
        self.tree.delete(*self.tree.get_children())
        n = len(self.log.rows)
        if self.cur_fault:
            cf, k = self.cur_fault, self.s
            self.tree.insert("", "end", tags=("open",), values=(
                n + 1, datetime.fromtimestamp(cf["t0"]).strftime("%Y-%m-%d %H:%M:%S"),
                "activa", fmt_dur(time.time() - cf["t0"]),
                fmt_num(cf["p_disparo"] * k.kp, "W"), fmt_num(cf["p_pico"] * k.kp, "W"),
                fmt_num(cf["limite"] * k.kp, "W"), fmt_num(cf["v"] * k.kv, "V"),
                fmt_num(cf["i1"] * k.ki, "A"), fmt_num(cf["i2"] * k.ki, "A"), ""))
        for i, r_ in enumerate(reversed(self.log.rows)):
            self.tree.insert("", "end", values=(
                n - i, r_.get("inicio", ""), r_.get("fin", ""),
                fmt_dur(float(r_.get("duracion_s") or 0)), r_.get("p_disparo", ""),
                r_.get("p_pico", ""), r_.get("limite", ""), r_.get("v", ""),
                r_.get("i1", ""), r_.get("i2", ""), r_.get("fin_por", "")))
        total = n + (1 if self.cur_fault else 0)
        if total == 0:
            self.lbl_hist.configure(text="Sin alarmas registradas.")
        else:
            dur = sum(float(r_.get("duracion_s") or 0) for r_ in self.log.rows)
            self.lbl_hist.configure(text=f"{total} alarma(s), {fmt_dur(dur)} en falla en total"
                                         + ("; una activa" if self.cur_fault else ""))

    def clear_history(self):
        if not self.log.rows:
            return
        if messagebox.askyesno("PM1", f"¿Borrar las {len(self.log.rows)} alarmas del registro?\n"
                                      "No se puede deshacer; exporta antes si las quieres guardar."):
            self.log.rows = []
            self.log.save()
            self.render_history()
            self.event("Registro de alarmas borrado", "warn")

    def export_history(self):
        dest = filedialog.asksaveasfilename(
            title="Exportar registro de alarmas", defaultextension=".csv",
            initialfile=f"alarmas_{datetime.now():%Y%m%d_%H%M}.csv",
            filetypes=[("CSV", "*.csv")])
        if dest:
            self.log.export(dest)
            self.event(f"Registro exportado a {dest}", "ok")

    def open_data_dir(self):
        d = data_dir()
        try:
            if sys.platform.startswith("win"):
                os.startfile(d)     # noqa: S606
            else:
                import subprocess
                subprocess.Popen(["xdg-open", d])
        except OSError as e:
            messagebox.showinfo("PM1", f"Carpeta de datos:\n{d}\n\n({e})")

    def demo_reset(self):
        if isinstance(self.dev, DemoDevice):
            self.dev.press_reset()

    def bell(self):
        try:
            self.root.bell()
        except tk.TclError:
            pass

    # ------------------------------------------------------------ limite
    def send_limit(self):
        if not self.running or not self.dev:
            return
        try:
            val = float(self.ent_lim.get().replace(",", ".").replace(" ", ""))
            if val <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("PM1", "Escribe un número mayor que cero.")
            return
        # con ajuste fino, la FPGA compara sin ajustar: se le manda el equivalente
        raw = int(round(val / self.s.kp))
        if not 1 <= raw <= 0xFFFFFFFF:
            messagebox.showerror("PM1", "Ese límite no cabe en 32 bits.")
            return
        try:
            self.dev.write(raw.to_bytes(4, "big"))
        except Exception as e:      # noqa: BLE001
            messagebox.showerror("PM1", f"No se pudo enviar.\n\n{e}")
            return
        extra = f" ({raw} W en la escala de la FPGA)" if self.s.adjusted else ""
        self.event(f"Consigna de límite enviada: {fmt_num(val, 'W')} W{extra}")

    # ------------------------------------------------------------ ajuste fino
    def fill_k(self):
        for k, e in self.k_entries.items():
            e.delete(0, "end")
            e.insert(0, f"{getattr(self.s, k):.4f}")

    def calibrate(self, key, src, entry):
        if not self.last:
            messagebox.showinfo("PM1", "Conéctate primero para tener una lectura.")
            return
        try:
            real = float(entry.get().replace(",", "."))
        except ValueError:
            messagebox.showerror("PM1", "Escribe el valor real medido.")
            return
        raw = getattr(self.last, src)            # lo que manda la FPGA, sin ajuste
        if raw < (5 if src == "v" else 0.1):
            messagebox.showerror("PM1", "La lectura es casi cero; aplica señal antes de ajustar.")
            return
        setattr(self.s, key, real / raw)
        self.s.kp = self.s.kv * self.s.ki
        self.s.save()
        self.fill_k()
        self.apply_units()
        unit = "V" if src == "v" else "A"
        self.event(f"Ajuste {key.replace('k', 'c').upper()} = {getattr(self.s, key):.4f} "
                   f"({real} {unit} real contra {fmt_num(raw, unit)} {unit} de la FPGA)", "ok")

    def save_k(self):
        try:
            vals = {k: float(e.get().replace(",", ".")) for k, e in self.k_entries.items()}
            if any(v <= 0 for v in vals.values()):
                raise ValueError
        except ValueError:
            messagebox.showerror("PM1", "Los factores deben ser números mayores que cero.")
            return
        for k, v in vals.items():
            setattr(self.s, k, v)
        self.s.save()
        self.apply_units()
        self.event("Factores de ajuste guardados", "ok")

    def kp_from_vi(self):
        try:
            kv = float(self.k_entries["kv"].get().replace(",", "."))
            ki = float(self.k_entries["ki"].get().replace(",", "."))
        except ValueError:
            return
        self.k_entries["kp"].delete(0, "end")
        self.k_entries["kp"].insert(0, f"{kv * ki:.4f}")

    def uncalibrate(self):
        self.s.kv = self.s.ki = self.s.kp = 1.0
        self.s.save()
        self.fill_k()
        self.apply_units()
        self.event("Ajuste fino quitado: valores tal como los mide la FPGA", "warn")

    def apply_units(self):
        # los puntos de la tendencia se guardan ya ajustados: se rehacen
        self.points = deque(maxlen=self.points.maxlen)
        self.ent_lim.delete(0, "end")
        lim = self.last.limit * self.s.kp if self.last else LIMIT_DEFAULT
        self.ent_lim.insert(0, f"{lim:.0f}")
        self.update_view()

    # ------------------------------------------------------------ vista
    def on_window(self):
        self.s.window_s = self.wins[self.win_var.get()]
        self.s.save()
        self.update_view()

    def toggle_rec(self):
        if self.rec_var.get():
            dest = filedialog.asksaveasfilename(
                title="Registrar mediciones", defaultextension=".csv",
                initialfile=f"mediciones_{datetime.now():%Y%m%d_%H%M}.csv",
                filetypes=[("CSV", "*.csv")])
            if not dest:
                self.rec_var.set(False)
                return
            self.rec_file = open(dest, "w", newline="", encoding="utf-8-sig")
            self.rec_writer = csv.writer(self.rec_file)
            self.rec_writer.writerow(["hora", "v_V", "i1_A", "i2_A", "p_W", "limite_W", "falla"])
            self.event(f"Registrando mediciones en {dest}", "ok")
        else:
            self.stop_rec()

    def stop_rec(self):
        if self.rec_file:
            self.rec_file.close()
            self.event("Registro de mediciones detenido")
        self.rec_file = None
        self.rec_writer = None

    def update_view(self):
        f, s = self.last, self.s
        if f:
            vals = {"p": fmt_num(f.p * s.kp, "W"), "v": fmt_num(f.v * s.kv, "V"),
                    "i1": fmt_num(f.i1 * s.ki, "A"), "i2": fmt_num(f.i2 * s.ki, "A")}
            for key, lbl in self.vals.items():
                lbl.configure(text=vals[key], fg=C["text"])
            if f.fault:
                self.vals["p"].configure(fg=C["hi"])
            for key, on in (("G", f.led_g), ("Y", f.led_y), ("R", f.led_r)):
                c, oid, col = self.lamps[key]
                c.itemconfigure(oid, fill=col if on else C["lamp_off"])
            self.lbl_relay.configure(
                text="Relé K1: activado, COM–NC abierto" if f.relay else "Relé K1: en reposo, COM–NC cerrado",
                fg=C["hi"] if f.relay else C["text"])
            self.lbl_lim_fpga.configure(text=f"Activo en la FPGA: {fmt_num(f.limit * s.kp, 'W')} W")
            self.cal["kv"].configure(text=f"{fmt_num(f.v, 'V')} V")
            self.cal["ki"].configure(text=f"{fmt_num(f.i1, 'A')} A")
            p_adj, lim_adj = f.p * s.kp, f.limit * s.kp
            self.gauge.set(p_adj, lim_adj, f.fault)
            if f.p < 0:
                self.lbl_pct.configure(text="P negativa: revisar SCT", fg=C["hi"])
            elif f.limit:
                self.lbl_pct.configure(text=f"{100 * f.p / f.limit:5.1f} %",
                                       fg=C["hi"] if f.fault else C["text"])
        else:
            for lbl in self.vals.values():
                lbl.configure(text="----", fg=C["dim"])
            for c, oid, col in self.lamps.values():
                c.itemconfigure(oid, fill=C["lamp_off"])
            self.lbl_relay.configure(text="Relé K1: sin dato", fg=C["muted"])
            self.lbl_lim_fpga.configure(text="Activo en la FPGA: sin dato")
            self.lbl_pct.configure(text="")
            self.gauge.set(None, None, False)
        self.update_alarm()
        self.chart.set_data(list(self.points), s.window_s)
        if self.cur_fault:
            self.render_history()
        if f:
            self.lbl_foot.configure(text=f"última trama {datetime.fromtimestamp(f.t):%H:%M:%S}   "
                                         f"tramas descartadas {self.bad_frames}   datos en {data_dir()}")
        else:
            self.lbl_foot.configure(text="Elige el puerto y conecta. Para probar sin tarjeta, "
                                         "elige «Demo (sin tarjeta)».")

    def update_alarm(self):
        f = self.last
        if self.cur_fault and f and f.fault:
            cf = self.cur_fault
            state = "reconocida" if self.acked else "sin reconocer"
            self.alm_text.configure(
                text=f"{datetime.fromtimestamp(cf['t0']):%H:%M:%S}   PM1.P   Sobrepotencia, "
                     f"{fmt_num(f.p * self.s.kp, 'W')} W / {fmt_num(f.limit * self.s.kp, 'W')} W   "
                     f"activa, {state}   ·   RESET (SW1) en la placa",
                fg=C["text"])
            self.alm_box.configure(text="1")
            if not self.acked:
                self.btn_ack.pack(side="right", padx=(0, 6), pady=3)
            else:
                self.btn_ack.pack_forget()
                self.alm_box.configure(bg=C["hi"])
            if isinstance(self.dev, DemoDevice):
                self.btn_demo_reset.pack(side="right", padx=6, pady=3)
            else:
                self.btn_demo_reset.pack_forget()
        else:
            self.alm_text.configure(text="Sin alarmas activas", fg=C["muted"])
            self.alm_box.configure(text="", bg=C["lamp_off"])
            self.btn_ack.pack_forget()
            self.btn_demo_reset.pack_forget()

    def blink_tick(self):
        # ISA-18.2: solo parpadea la alarma activa que no se ha reconocido
        self.blink = not self.blink
        if self.cur_fault and not self.acked:
            self.alm_box.configure(bg=C["hi"] if self.blink else C["hi_bg"])
        self.root.after(500, self.blink_tick)

    # ------------------------------------------------------------ bitacora
    def event(self, text, tag=None):
        t = self.txt_ev
        t.configure(state="normal")
        t.insert("1.0", text + "\n", tag or ())
        t.insert("1.0", f"{datetime.now():%Y-%m-%d %H:%M:%S}  ", "t")
        t.configure(state="disabled")

    def on_close(self):
        if self.cur_fault:
            self.close_fault("se cerró la app")
        self.stop_rec()
        self.running = False
        try:
            if self.dev:
                self.dev.close()
        except Exception:           # noqa: BLE001
            pass
        self.root.destroy()


def main():
    if sys.platform.startswith("win"):
        try:                         # nitidez en pantallas con escala
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:            # noqa: BLE001
            pass
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
