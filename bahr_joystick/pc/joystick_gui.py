"""BAHR - basit joystick arayuzu (laptop tarafi).

Fareyle joystick'i surukle: yukari = ileri, asagi = geri, sag/sol = donus.
Birakinca joystick ortaya doner (motorlar durur). BOSLUK veya DISARM = motorlari devreden cikar.
Fiziksel joystick (Logitech Extreme 3D) takiliysa o kullanilir: Eksen 3
(gaz kolu) ileri gaz (en arka %0, en on %100), Eksen 4 (cubugu dondurme) donus; Dugme 1
(tetik) basiliyken bunlarin yerine Eksen 2 (Y) ileri/geri, Eksen 1 (X) donus;
ARM arayuzden; cikarilirsa DISARM.
Komutlar Pi'deki boat_control.py'ye UDP ile saniyede 20 kez gider.

Calistirma:  py joystick_gui.py --host 10.43.0.1
"""
import argparse
import ctypes
import json
import math
import os
import socket
import sys
import threading
import time
import tkinter as tk
import uuid

import customtkinter as ctk

SEND_HZ = 20
LINK_TIMEOUT = 0.5

# --- tasarim: koyu tema, kartlar ---
BG = "#0b0f14"       # pencere zemini
CARD = "#141a22"     # kart
CARD2 = "#1b2330"    # kart icindeki koyu alan (cizim zemini, ikincil satir)
BORDER = "#263041"
FG = "#e6edf3"
MUTED = "#8b949e"
GREEN = "#3fb950"
RED = "#f85149"
AMBER = "#d29922"
BLUE = "#4493f8"
FONT = "Segoe UI"
MONO = "Cascadia Mono"

_BTN = {  # tur -> (zemin, uzerine gelince, yazi)
    "neutral": ("#232c3a", "#2e3a4d", FG),
    "primary": (BLUE, "#5aa2ff", "#ffffff"),
    "danger": (RED, "#ff6a62", "#ffffff"),
    "success": ("#238636", "#2ea043", "#ffffff"),
    "warning": ("#9e6a03", "#bb8009", "#ffffff"),
}


def button(parent, text, command, kind="neutral", height=34, width=0, size=12):
    bg, hover, fg = _BTN[kind]
    return ctk.CTkButton(parent, text=text, command=command, fg_color=bg, hover_color=hover, text_color=fg,
                         corner_radius=10, height=height, width=width, font=(FONT, size, "bold"))


def set_button(b, text=None, kind=None, state=None):
    kw = {}
    if text is not None:
        kw["text"] = text
    if kind is not None:
        bg, hover, fg = _BTN[kind]
        kw.update(fg_color=bg, hover_color=hover, text_color=fg)
    if state is not None:
        kw["state"] = state
    b.configure(**kw)


def card(parent, title, right=None):
    """Yuvarlak koseli kart. -> (kart, baslik satiri). Icerik kartin icine pack edilir."""
    f = ctk.CTkFrame(parent, fg_color=CARD, corner_radius=14, border_width=1, border_color=BORDER)
    head = tk.Frame(f, bg=CARD)
    head.pack(fill="x", padx=16, pady=(12, 6))
    tk.Label(head, text=title.upper(), fg=MUTED, bg=CARD, font=(FONT, 9, "bold")).pack(side="left")
    return f, head


class Link:
    def __init__(self, host, port):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))  # Windows'ta bind'siz sokette recvfrom hata verir
        self.sock.setblocking(False)
        self.sid = uuid.uuid4().hex[:8]
        self.seq = 0
        self.status = None
        self.last_rx = 0.0
        self._rx = []
        self.on_packet = None  # her durum paketi icin cagrilir (oturum kaydi)
        self._seq_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._cmd, self._cmd_t = None, 0.0
        self._sender, self._stop_sender = None, False
        self.stale = False      # gonderici bayat komutla mi calisiyor (arayuz takildi)

    def send(self, arm, thr, yaw, hh=False, nav=None, mission=None):
        with self._seq_lock:
            self.seq += 1
            msg = {"sid": self.sid, "seq": self.seq, "arm": arm, "thr": round(thr, 3), "yaw": round(yaw, 3),
                   "hh": hh, "nav": nav, "mission": mission}
            self.send_raw(msg)

    # --- ayri is parcaciginda gonderim ---
    # 2026-12-04: Pi 0.5 s komut gelmezse DISARM eder ve "once DISARM, sonra ARM" bekler. Komutlar Tk
    # dongusunden gidince, dongunun her durusu (dosya penceresi 0.7 s, yuk altinda 0.3 s'lik takilmalar,
    # ustune telsiz gecikmesi) tekneyi durdurabiliyordu. Artik arayuz yalnizca son komutu birakir; bu is
    # parcacigi saniyede SEND_HZ kez gonderir.
    STALE_ZERO_S = 0.3   # arayuz bundan uzun guncellemediyse gaz/donus 0 (joystick bilgisi bayat)
    STALE_STOP_S = 5.0   # bundan uzun donduysa hic gonderme: arayuz gercekten coktu, Pi emniyeti devreye girsin

    def set_command(self, arm, thr, yaw, hh=False, nav=None, mission=None):
        with self._cmd_lock:
            self._cmd = (arm, thr, yaw, hh, nav, mission)
            self._cmd_t = time.monotonic()

    def start_sender(self):
        if self._sender is None:
            self._sender = threading.Thread(target=self._sender_loop, daemon=True)
            self._sender.start()

    def stop_sender(self):
        self._stop_sender = True
        if self._sender is not None:
            self._sender.join(timeout=1.0)

    def _sender_loop(self):
        period = 1.0 / SEND_HZ
        nxt = time.monotonic()
        while not self._stop_sender:
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
            with self._cmd_lock:
                c, t = self._cmd, self._cmd_t
            if c is None:
                continue
            age = time.monotonic() - t
            if age > self.STALE_STOP_S:
                continue
            if age > self.STALE_ZERO_S:
                c = (c[0], 0.0, 0.0) + c[3:]
            self.send(*c)
            self.stale = age > self.STALE_ZERO_S

    def send_raw(self, msg):
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.addr)
        except OSError:
            pass

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)  # durum paketi IMU/derinlik/olcumlerle buyudu
            except BlockingIOError:
                return
            except ConnectionResetError:  # Windows: karsi port kapaliysa ICMP'den gelir
                continue
            except OSError:
                return
            try:
                self.status = json.loads(data)
                self.last_rx = time.monotonic()
                self._rx.append(self.last_rx)
            except ValueError:
                continue
            if self.on_packet:  # oturum kaydi: arada kalan paketler de yazilsin
                self.on_packet(self.status)

    def rate(self):
        """Son 1 saniyede gelen durum paketi sayisi (Pi 10 Hz gonderir)."""
        now = time.monotonic()
        self._rx = [t for t in self._rx if now - t < 1.0]
        return len(self._rx)

    def alive(self):
        return time.monotonic() - self.last_rx < LINK_TIMEOUT


class Joystick(tk.Canvas):
    def __init__(self, master, size=320):
        super().__init__(master, width=size, height=size, bg=CARD, highlightthickness=0)
        self.c = size / 2
        self.r = size / 2 - 30
        self.knob_r = 28
        self.x = self.y = 0.0  # -1..1; y pozitif = ileri, x pozitif = saga
        c, r = self.c, self.r
        self.create_oval(c - r, c - r, c + r, c + r, outline=BORDER, width=2, fill=CARD2)
        self.create_oval(c - r / 2, c - r / 2, c + r / 2, c + r / 2, outline=BORDER, width=1, dash=(3, 4))
        self.create_line(c - r, c, c + r, c, fill=BORDER)
        self.create_line(c, c - r, c, c + r, fill=BORDER)
        for text, x, y in (("İLERİ", c, 12), ("GERİ", c, size - 12), ("SOL", 18, c), ("SAĞ", size - 18, c)):
            self.create_text(x, y, text=text, fill=MUTED, font=(FONT, 8, "bold"))
        k = self.knob_r
        self.halo = self.create_oval(c - k - 6, c - k - 6, c + k + 6, c + k + 6, fill="#1d3557", outline="")
        self.knob = self.create_oval(c - k, c - k, c + k, c + k, fill=BLUE, outline="#9cc3ff", width=2)
        self.bind("<ButtonPress-1>", self._move)
        self.bind("<B1-Motion>", self._move)
        self.bind("<ButtonRelease-1>", lambda e: self.center())

    def _move(self, e):
        dx, dy = (e.x - self.c) / self.r, (self.c - e.y) / self.r
        d = (dx * dx + dy * dy) ** 0.5
        if d > 1:
            dx, dy = dx / d, dy / d
        self.x, self.y = dx, dy
        self._draw()

    def center(self):
        self.set_pos(0.0, 0.0)

    def set_pos(self, x, y):
        self.x, self.y = x, y
        self._draw()

    def _draw(self):
        cx, cy, k = self.c + self.x * self.r, self.c - self.y * self.r, self.knob_r
        self.coords(self.knob, cx - k, cy - k, cx + k, cy + k)
        self.coords(self.halo, cx - k - 6, cy - k - 6, cx + k + 6, cy + k + 6)


class _JOYINFOEX(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in ("dwSize", "dwFlags", "dwXpos", "dwYpos", "dwZpos", "dwRpos", "dwUpos",
                                               "dwVpos", "dwButtons", "dwButtonNumber", "dwPOV", "dwRes1", "dwRes2")]


class HwJoystick:
    """Windows winmm uzerinden fiziksel joystick (Logitech Extreme 3D Pro).

    Esleme adim adim kuruluyor (bkz. read_controls): gaz kolu modu ve tetik basiliyken cubuk modu.
    ARM/DISARM arayuzden yapilir.
    """

    def __init__(self, winmm, dev_id):
        self._winmm, self.id = winmm, dev_id
        # surucu baglandiktan sonra bir sure eksenleri ortada (32767) veriyor = %50 gaz; bu surede gaz 0
        self._ready_at = time.monotonic() + 0.5

    @classmethod
    def find(cls):
        if not sys.platform.startswith("win"):
            return None
        winmm = ctypes.WinDLL("winmm")
        for i in range(16):
            info = _JOYINFOEX(dwSize=ctypes.sizeof(_JOYINFOEX), dwFlags=0xFF)
            if winmm.joyGetPosEx(i, ctypes.byref(info)) == 0:
                return cls(winmm, i)
        return None

    AXES = (("X", "dwXpos"), ("Y", "dwYpos"), ("Z", "dwZpos"), ("R", "dwRpos"), ("U", "dwUpos"), ("V", "dwVpos"))

    def read_raw(self):
        """Butun kanallar ham haliyle (kanal penceresi icin); dugme kenar takibine dokunmaz."""
        info = _JOYINFOEX(dwSize=ctypes.sizeof(_JOYINFOEX), dwFlags=0xFF)
        if self._winmm.joyGetPosEx(self.id, ctypes.byref(info)) != 0:
            return None
        return {"axes": [(name, getattr(info, field)) for name, field in self.AXES],
                "buttons": [bool(info.dwButtons & (1 << b)) for b in range(32)],
                "pov": None if info.dwPOV == 0xFFFF else info.dwPOV / 100.0}

    THROTTLE_DEADZONE = 0.03  # gaz kolu en arkadayken titreme motoru dondurmesin
    STICK_DEADZONE = 0.08  # cubuk kendiliginden tam ortaya donmuyor

    @staticmethod
    def _centered(raw, dz):
        """0..65535 ham eksen -> -1..1, ortada olu bolge."""
        v = (raw - 32767.5) / 32767.5
        return 0.0 if abs(v) < dz else max(-1.0, min(1.0, math.copysign((abs(v) - dz) / (1 - dz), v)))

    def read_controls(self):
        """(gaz -1..1, donus -1..1, mod) ya da kopuksa None.

        Dugme 1 (tetik) basiliyken 'cubuk' modu: Eksen 2 (Y) ileri/geri, Eksen 1 (X) donus.
        Degilse 'gaz kolu' modu: Eksen 3 (Z) ileri gaz 0..1 (en arka 0), Eksen 4 (R) donus.
        """
        raw = self.read_raw()
        if raw is None:
            return None
        if time.monotonic() < self._ready_at:
            return 0.0, 0.0, "bekleniyor"
        axes, dz = dict(raw["axes"]), self.STICK_DEADZONE
        if raw["buttons"][0]:
            return -self._centered(axes["Y"], dz), self._centered(axes["X"], dz), "çubuk"  # ileri = kucuk Y
        g = 1.0 - axes["Z"] / 65535.0
        throttle = 0.0 if g < self.THROTTLE_DEADZONE else min(1.0, g)
        return throttle, self._centered(axes["R"], dz), "gaz kolu"


class ChannelWindow(tk.Toplevel):
    """Fiziksel joystick'in butun kanallarini canli gosterir (hangi kanal ne ise yarar, bulmak icin)."""

    BW, BH = 300, 16

    def __init__(self, master):
        super().__init__(master, bg=BG, padx=16, pady=12)
        self.title("Joystick Kanalları")
        self.resizable(False, False)
        self.hw = HwJoystick.find()
        self.status = tk.Label(self, text="", fg=MUTED, bg=BG, font=("Segoe UI", 10), anchor="w")
        self.status.pack(fill="x")
        tk.Label(self, text="Çubuğu, gaz kolunu ve düğmeleri oynat; hareket eden kanal sarı yanar.",
                 fg=MUTED, bg=BG, font=("Segoe UI", 9), anchor="w").pack(fill="x", pady=(0, 8))

        tk.Label(self, text="EKSENLER", fg=FG, bg=BG, font=("Segoe UI", 10, "bold"), anchor="w").pack(fill="x")
        axes = tk.Frame(self, bg=BG)
        axes.pack(fill="x", pady=(2, 10))
        self.axis_rows = []
        for n, (name, _) in enumerate(HwJoystick.AXES):
            lbl = tk.Label(axes, text=f"Eksen {n + 1} ({name})", fg=FG, bg=BG, font=("Segoe UI", 10), width=13,
                           anchor="w")
            lbl.grid(row=n, column=0, pady=2)
            cv = tk.Canvas(axes, width=self.BW, height=self.BH, bg="#262626", highlightthickness=0)
            cv.grid(row=n, column=1, padx=8)
            cv.create_line(self.BW / 2, 0, self.BW / 2, self.BH, fill="#555")
            fill = cv.create_rectangle(0, 2, 0, self.BH - 2, fill=BLUE, outline="")
            val = tk.Label(axes, text="", fg=FG, bg=BG, font=("Consolas", 10), width=16, anchor="w")
            val.grid(row=n, column=2)
            self.axis_rows.append({"lbl": lbl, "cv": cv, "fill": fill, "val": val, "last": None, "moved": 0.0,
                                   "ever_nonzero": False})

        tk.Label(self, text="DÜĞMELER", fg=FG, bg=BG, font=("Segoe UI", 10, "bold"), anchor="w").pack(fill="x")
        btns = tk.Frame(self, bg=BG)
        btns.pack(fill="x", pady=(2, 10))
        self.btn_cells = []
        for b in range(12):
            cell = tk.Label(btns, text=f"{b + 1}", width=4, height=2, fg=FG, bg="#2d333b",
                            font=("Segoe UI", 10, "bold"))
            cell.grid(row=b // 6, column=b % 6, padx=3, pady=3)
            self.btn_cells.append(cell)

        pov = tk.Frame(self, bg=BG)
        pov.pack(fill="x")
        tk.Label(pov, text="ŞAPKA (POV)", fg=FG, bg=BG, font=("Segoe UI", 10, "bold")).pack(side="left")
        self.pov = tk.Label(pov, text="—", fg=MUTED, bg=BG, font=("Consolas", 11))
        self.pov.pack(side="left", padx=12)
        self._tick()

    def _tick(self):
        if not self.winfo_exists():
            return
        if self.hw is None:
            self.hw = HwJoystick.find()
        raw = self.hw.read_raw() if self.hw else None
        if raw is None:
            self.hw = None
            self.status.configure(text="⚠ Joystick bulunamadı (USB'ye takılı mı?)", fg=RED)
        else:
            self.status.configure(text=f"🎮 Joystick bağlı (Windows kimliği {self.hw.id})", fg=GREEN)
            now = time.monotonic()
            for row, (name, v) in zip(self.axis_rows, raw["axes"]):
                if row["last"] is not None and abs(v - row["last"]) > 1500:
                    row["moved"] = now
                    row["last"] = v
                elif row["last"] is None:
                    row["last"] = v
                row["ever_nonzero"] |= v != 0
                if not row["ever_nonzero"]:  # bu joystick'te olmayan eksen hep 0 doner
                    row["lbl"].configure(fg="#555")
                    row["val"].configure(text="sinyal yok", fg="#555")
                    row["cv"].coords(row["fill"], 0, 0, 0, 0)
                    continue
                row["val"].configure(fg=FG)
                pct = (v - 32767.5) / 32767.5 * 100
                x = v / 65535 * self.BW
                row["cv"].coords(row["fill"], min(self.BW / 2, x), 2, max(self.BW / 2, x), self.BH - 2)
                active = now - row["moved"] < 0.8
                row["cv"].itemconfig(row["fill"], fill=AMBER if active else BLUE)
                row["lbl"].configure(fg=AMBER if active else FG)
                row["val"].configure(text=f"{v:5d}  {pct:+6.1f}%")
            for cell, on in zip(self.btn_cells, raw["buttons"]):
                cell.configure(bg=GREEN if on else "#2d333b")
            self.pov.configure(text="basılı değil" if raw["pov"] is None else f"{raw['pov']:.0f}°",
                               fg=MUTED if raw["pov"] is None else AMBER)
        self.after(50, self._tick)


class Bar(tk.Canvas):
    """1000..2000 us araligini ortadan sola/saga dolan cubukla gosterir."""

    def __init__(self, master, width=260, height=18):
        super().__init__(master, width=width, height=height, bg=CARD2, highlightthickness=0)
        self.w, self.h = width, height
        self.create_line(width / 2, 0, width / 2, height, fill=BORDER, width=2)
        self.fill = self.create_rectangle(width / 2, 2, width / 2, height - 2, fill=GREEN, outline="")

    def set(self, us):
        v = max(-1.0, min(1.0, (us - 1500) / 500)) if us else 0.0
        mid = self.w / 2
        x = mid + v * mid
        self.coords(self.fill, min(mid, x), 2, max(mid, x), self.h - 2)
        self.itemconfig(self.fill, fill=GREEN if v >= 0 else AMBER)


def _rot(yaw, pitch, roll):
    """Govde -> dunya donusum matrisi; X ileri (bas), Y sol, Z yukari; Rz(yaw)·Ry(pitch)·Rx(roll)."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def _box(x0, x1, y0, y1, z0, z1):
    v = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    faces = ((0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5))
    return [[v[i] for i in f] for f in faces]


def _hull(yc, w=0.07, x0=-0.5, x1=0.32, tip=0.56, zb=-0.09, zt=0.04):
    """Bir katamaran govdesi: kutu + sivri bas."""
    faces = _box(x0, x1, yc - w, yc + w, zb, zt)[:1] + _box(x0, x1, yc - w, yc + w, zb, zt)[2:]
    lt, rt, lb, rb = (x1, yc + w, zt), (x1, yc - w, zt), (x1, yc + w, zb), (x1, yc - w, zb)
    tt, tb = (tip, yc, zt), (tip, yc, zb + 0.05)
    faces += [[lt, tt, tb, lb], [rt, tt, tb, rb], [lt, rt, tt], [lb, rb, tb]]
    return faces


def _boat_parts():
    hull, deck, bow = "#c9d1d9", "#3b6ea8", AMBER
    return ([(f, hull) for f in _hull(0.3) + _hull(-0.3)]
            + [(f, deck) for f in _box(-0.32, 0.26, -0.3, 0.3, 0.04, 0.07)]
            + [([(0.24, 0.1, 0.075), (0.24, -0.1, 0.075), (0.42, 0, 0.075)], bow)])


def _boat_cam():
    az, el = math.radians(-25), math.radians(28)  # kamera: arkadan, biraz sagdan ve yukaridan
    d = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), -math.sin(el))
    r = (d[1], -d[0], 0.0)
    n = math.hypot(*r)
    r = (r[0] / n, r[1] / n, 0.0)
    u = (r[1] * d[2] - r[2] * d[1], r[2] * d[0] - r[0] * d[2], r[0] * d[1] - r[1] * d[0])
    return r, u, d


BOAT_PARTS, BOAT_CAM = _boat_parts(), _boat_cam()
IMU_W, IMU_H = 210, 112  # haritanin sag alt kosesindeki 3B tekne


def boat_scene(w, h, yaw_deg, pitch_deg, roll_deg):
    """IMU acilarina gore donen basit 3B katamaran (arkadan-yukaridan bakis), w x h alana izdusum.
    -> (izgara cizgileri [(x0, y0, x1, y1)], cokgenler [([x, y, ...], renk)] arkadan one cizim sirasiyla).
    Tk tuvali ve Leaflet sayfasi ayni sahneyi cizer."""
    r, u, d = BOAT_CAM
    k = 1.25 * 420 * w / 448  # kucuk kutuda tekne buyuk dursun; +-15° egimde de kutuya sigar

    def proj(p):
        depth = sum(a * b for a, b in zip(p, d))
        s = k / (2.4 + depth)
        return (w / 2 + s * sum(a * b for a, b in zip(p, r)), 0.44 * h - s * sum(a * b for a, b in zip(p, u)), depth)

    lines = []
    for i in range(-4, 5):  # su yuzeyi izgarasi (dunyaya sabit; yon degisimini gosterir)
        g = i * 0.25
        for a, b in (((g, -1, -0.12), (g, 1, -0.12)), ((-1, g, -0.12), (1, g, -0.12))):
            (x0, y0, _), (x1, y1, _) = proj(a), proj(b)
            lines.append((x0, y0, x1, y1))
    R = _rot(*(math.radians(v) for v in (yaw_deg, pitch_deg, roll_deg)))
    polys = []
    for face, color in BOAT_PARTS:
        world = [tuple(sum(R[i][j] * p[j] for j in range(3)) for i in range(3)) for p in face]
        pts = [proj(p) for p in world]
        a, b, c = world[0], world[1], world[2]
        e1, e2 = [b[i] - a[i] for i in range(3)], [c[i] - a[i] for i in range(3)]
        nrm = (e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0])
        ln = math.hypot(*nrm) or 1.0
        light = 0.45 + 0.55 * abs(nrm[2] * 0.8 + nrm[1] * 0.2) / ln
        polys.append((sum(p[2] for p in pts) / len(pts), [c for p in pts for c in p[:2]], _shade(color, light)))
    return lines, [(pts, color) for _, pts, color in sorted(polys, key=lambda t: -t[0])]


class ImuCanvas(tk.Canvas):
    """Tk haritasinda (--map tk) sag alt kosedeki kucuk 3B tekne; Leaflet'te ayni sahneyi map.html cizer."""

    def __init__(self, master, on_zero=None):
        super().__init__(master, width=IMU_W, height=IMU_H + 22, bg=CARD2, highlightthickness=1,
                         highlightbackground=BORDER)
        if on_zero:
            self.bind("<Double-Button-1>", lambda e: on_zero())

    def show(self, lines, polys, text, state, color):
        self.delete("all")
        for ln in lines:
            self.create_line(*ln, fill="#25344a")
        for pts, col in polys:
            self.create_polygon(pts, fill=col, outline=CARD2)
        self.create_text(8, IMU_H + 11, anchor="w", text=text, fill=FG, font=(MONO, 8))
        self.create_text(IMU_W - 8, IMU_H + 11, anchor="e", text=state, fill=color, font=(FONT, 8, "bold"))


def _shade(hex_color, k):
    r, g, b = (int(hex_color[i:i + 2], 16) for i in (1, 3, 5))
    return "#%02x%02x%02x" % tuple(min(255, int(c * k)) for c in (r, g, b))


class VideoReceiver:
    """Pi'deki camera_stream.sh'a TCP ile baglanip H.264'u cozer; son kareyi tutar (arka plan)."""

    def __init__(self, host, port=5600, size=(480, 270)):
        self.addr, self.size = (host, port), size
        self._lock = threading.Lock()
        self.frame, self.frame_t, self.fps, self.error = None, 0.0, 0.0, ""
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            import av
        except ImportError:
            self.error = "PyAV kurulu değil (py -m pip install av)"
            return
        while True:
            try:
                with socket.create_connection(self.addr, timeout=3) as s:
                    s.settimeout(3)
                    codec = av.CodecContext.create("h264", "r")
                    codec.thread_count = 1  # cok is parcacigi gecikme ekliyor
                    codec.options = {"flags": "low_delay"}
                    self.error, count, t0 = "", 0, time.monotonic()
                    while True:
                        data = s.recv(65536)
                        if not data:
                            raise ConnectionError("yayin kapandı")
                        for pkt in codec.parse(data):
                            try:
                                frames = codec.decode(pkt)
                            except av.error.InvalidDataError:
                                # yayina ortadan katilinca ilk anahtar kareye kadar P kareler cozulemez; atla
                                continue
                            for f in frames:
                                img = f.to_image().resize(self.size)
                                count += 1
                                now = time.monotonic()
                                if now - t0 >= 1.0:
                                    self.fps, count, t0 = count / (now - t0), 0, now
                                with self._lock:
                                    self.frame, self.frame_t = img, now
            except Exception as e:  # baglanti yok, yayin yok, bozuk veri
                self.error = f"{type(e).__name__}: {e}"
                time.sleep(2.0)

    def latest(self):
        with self._lock:
            return self.frame, time.monotonic() - self.frame_t


class VideoPanel(tk.Frame):
    def __init__(self, master, receiver, head):
        super().__init__(master, bg=CARD)
        self.rx = receiver
        w, h = receiver.size
        self.canvas = tk.Canvas(self, width=w, height=h, bg=CARD2, highlightthickness=0)
        self.canvas.pack()
        self._img_item = self.canvas.create_image(0, 0, anchor="nw")
        self._placeholder = self.canvas.create_text(w / 2, h / 2, text="görüntü bekleniyor", fill=MUTED,
                                                    font=(FONT, 11))
        self.state_lbl = tk.Label(head, text="", fg=MUTED, bg=CARD, font=(FONT, 9))
        self.state_lbl.pack(side="right")
        self._photo = None
        self._shown = None

    def resize(self, w, h):
        """Goruntu alanini degistirir (sol menu kapaninca kamera buyur); cozucu sonraki kareyi bu boyda verir."""
        if (w, h) == tuple(self.rx.size):
            return
        self.rx.size = (w, h)
        self.canvas.configure(width=w, height=h)
        self.canvas.coords(self._placeholder, w / 2, h / 2)

    def update_video(self):
        frame, age = self.rx.latest()
        if frame is None or age > 2.0:
            err = self.rx.error
            why = ("yayın kapalı" if "Refused" in err or "reddetti" in err else "bağlantı yok" if err
                   else "bağlanıyor…")
            self.state_lbl.configure(text=f"● {why}", fg=RED if frame else MUTED)
            return
        if frame is not self._shown:
            from PIL import ImageTk
            self._photo = ImageTk.PhotoImage(frame)
            self.canvas.itemconfig(self._img_item, image=self._photo)
            self.canvas.itemconfig(self._placeholder, text="")
            self._shown = frame
        self.state_lbl.configure(text=f"● canlı · {self.rx.fps:.0f} fps", fg=GREEN)


FIX_NAMES = {  # BESTPOSA/HEADINGA konum tipi -> (etiket, renk)
    "NONE": ("FIX YOK", RED), "SINGLE": ("TEK (≈1-3 m)", AMBER), "PSRDIFF": ("DGPS", AMBER),
    "SBAS": ("SBAS", AMBER), "NARROW_FLOAT": ("RTK FLOAT", BLUE), "L1_FLOAT": ("RTK FLOAT", BLUE),
    "IONOFREE_FLOAT": ("RTK FLOAT", BLUE), "NARROW_INT": ("RTK FIX", GREEN), "L1_INT": ("RTK FIX", GREEN),
    "WIDE_INT": ("RTK FIX", GREEN),
}


ESRI_IMAGERY = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"
IMAGERY_MAX_ZOOM = 19  # 2026-11-03: tekne bolgesinde Esri 20+ seviyede "goruntu yok" karosu veriyor
MAP_MAX_ZOOM = 22


def overzoom_map_class(base):
    """IMAGERY_MAX_ZOOM'dan sonrasini en yakin gercek karoyu kirpip buyuterek ciz (bulanik ama bos degil)."""

    class OverzoomMapView(base):
        _parents, _parents_lock = {}, threading.Lock()

        def _parent_tile(self, x, y):
            key = (x, y)
            with self._parents_lock:
                if key in self._parents:
                    return self._parents[key]
            import io

            import requests
            from PIL import Image
            url = ESRI_IMAGERY.format(z=IMAGERY_MAX_ZOOM, x=x, y=y)
            img = Image.open(io.BytesIO(requests.get(url, headers={"User-Agent": "BAHR"}, timeout=10).content))
            img = img.convert("RGB")
            with self._parents_lock:
                if len(self._parents) > 400:
                    self._parents.clear()
                self._parents[key] = img
            return img

        def request_image(self, zoom, x, y, db_cursor=None):
            if zoom <= IMAGERY_MAX_ZOOM:
                return super().request_image(zoom, x, y, db_cursor)
            try:
                from PIL import Image, ImageTk
                d = zoom - IMAGERY_MAX_ZOOM
                f = 2 ** d
                parent = self._parent_tile(x >> d, y >> d)
                sub = parent.width // f
                ox, oy = (x - (x >> d) * f) * sub, (y - (y >> d) * f) * sub
                img = parent.crop((ox, oy, ox + sub, oy + sub)).resize((self.tile_size, self.tile_size),
                                                                        Image.BILINEAR)
                if not self.running:
                    return self.empty_tile_image
                image_tk = ImageTk.PhotoImage(img)
                self.tile_image_cache[f"{zoom}{x}{y}"] = image_tk
                return image_tk
            except Exception:  # internet yok, bozuk karo: kutuphanenin kendi davranisi gibi bos karo
                return self.empty_tile_image

    return OverzoomMapView


_dot_cache = {}


def dot_icon(color, size=9):
    key = (color, size)
    if key not in _dot_cache:
        from PIL import Image, ImageDraw, ImageTk
        k = 4
        img = Image.new("RGBA", (size * k, size * k), (0, 0, 0, 0))
        ImageDraw.Draw(img).ellipse([k, k, size * k - k, size * k - k], fill=color, outline=(13, 17, 23, 255),
                                    width=k)
        _dot_cache[key] = ImageTk.PhotoImage(img.resize((size, size), Image.LANCZOS))
    return _dot_cache[key]


_boat_cache = {}


def boat_icon(heading, src):
    """Burun yonune dondurulmus ok (kuzeyden saat yonu). GNSS mavi, IMU yedegi turuncu, yon yoksa daire."""
    key = (None if heading is None else int(round(heading / 2.0)) * 2 % 360, src)
    if key not in _boat_cache:
        from PIL import Image, ImageDraw, ImageTk
        s, k = 56, 4  # 4 kat buyuk ciz, kucult: kenarlar yumusak
        img = Image.new("RGBA", (s * k, s * k), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)
        fill = {"gnss": (88, 166, 255, 255), "ins": (121, 192, 255, 255),
                "imu": (210, 153, 34, 255)}.get(src, (139, 148, 158, 255))
        if key[0] is None:
            d.ellipse([16 * k, 16 * k, 40 * k, 40 * k], fill=fill, outline=(255, 255, 255, 255), width=3 * k)
        else:
            pts = [(28, 3), (46, 50), (28, 40), (10, 50)]  # yukari = kuzey bakan ok
            d.polygon([(x * k, y * k) for x, y in pts], fill=fill, outline=(255, 255, 255, 255), width=3 * k)
            img = img.rotate(-key[0], resample=Image.BICUBIC)  # PIL saatin tersine doner
        _boat_cache[key] = ImageTk.PhotoImage(img.resize((s, s), Image.LANCZOS))
    return _boat_cache[key], key


def _route_gap(a, b):
    """Iki rota parcasi arasinda duz gecis var mi (0.5 m'den uzak)."""
    k = math.cos(math.radians(a[0]))
    return math.hypot((b[0] - a[0]) * 111320.0, (b[1] - a[1]) * 111320.0 * k) > 0.5


class TkMapView:
    """tkintermapview ile harita (varsayilan). LeafletMapView ile ayni metotlar."""

    name = "tk"

    def __init__(self, parent, events):
        import tkintermapview
        self.events = events  # (tur, veri) -> MapPanel
        self.map = overzoom_map_class(tkintermapview.TkinterMapView)(parent, corner_radius=10, bg_color=CARD)
        self.map.pack(fill="both", expand=True)
        # OSM'nin kendi sunuculari bu kutuphaneyi 403 ile engelliyor; uydu goruntusu suda da daha kullanisli
        self.map.set_tile_server(ESRI_IMAGERY, max_zoom=MAP_MAX_ZOOM)
        tk.Label(parent, text="Görüntü: Esri World Imagery", fg=MUTED, bg=CARD, font=(FONT, 8)).pack(anchor="e")
        self.map.set_position(39.0, 35.0)  # konum gelene kadar Turkiye
        self.map.set_zoom(6)
        self.map.add_right_click_menu_command(label="Buraya git", pass_coords=True,
                                              command=lambda c: events("goto", (c[0], c[1])))
        self.map.add_right_click_menu_command(label="Ev noktası yap", pass_coords=True,
                                              command=lambda c: events("home", (c[0], c[1])))
        self.home_marker = None
        self.map.add_left_click_map_command(lambda c: events("click", (c[0], c[1])))
        self.boat = self.track_line = self.goto_marker = self.goto_line = self.area_shape = None
        self._icon_key = None
        self.track = []
        self.plan_paths = []
        self.soundings = []

    def set_view(self, lat, lon, zoom=None):
        self.map.set_position(lat, lon)
        if zoom is not None:
            self.map.set_zoom(zoom)

    def set_boat(self, lat, lon, hdg, src):
        icon, key = boat_icon(hdg, src)
        if self.boat is None:
            self.boat = self.map.set_marker(lat, lon, text="BAHR", text_color="white", icon=icon,
                                            icon_anchor="center", font=(FONT, 10, "bold"))
            self._icon_key = key
            return
        self.boat.set_position(lat, lon)
        if key != self._icon_key:
            self.boat.change_icon(icon)
            self._icon_key = key

    def track_add(self, pt):
        self.track.append(pt)
        self.track = self.track[-5000:]
        if len(self.track) >= 2:
            if self.track_line:
                self.track_line.delete()
            self.track_line = self.map.set_path(self.track, color=BLUE, width=2)

    def track_clear(self):
        self.track = []
        if self.track_line:
            self.track_line.delete()
            self.track_line = None

    def set_goto(self, pt):
        if self.goto_marker:
            self.goto_marker.delete()
            self.goto_marker = None
        if pt:
            self.goto_marker = self.map.set_marker(*pt, text="HEDEF", text_color="white",
                                                   marker_color_circle="#1f6feb", marker_color_outside="#58a6ff",
                                                   font=(FONT, 10, "bold"))

    def set_home(self, pt):
        if self.home_marker:
            self.home_marker.delete()
        self.home_marker = self.map.set_marker(*pt, text="EV", text_color="white", marker_color_circle="#238636",
                                               marker_color_outside=GREEN, font=(FONT, 10, "bold"))

    def set_goto_line(self, a, b):
        if self.goto_line:
            self.goto_line.delete()
            self.goto_line = None
        if a and b:
            self.goto_line = self.map.set_path([a, b], color="#58a6ff", width=2)

    can_edit = False  # surukleyerek duzenleme yalnizca Leaflet'te

    def set_area(self, corners, editable=False, drawing=False):
        if self.area_shape:
            self.area_shape.delete()
            self.area_shape = None
        if len(corners) >= 3:
            self.area_shape = self.map.set_polygon(corners, outline_color=AMBER, fill_color=None, border_width=2)
        elif len(corners) == 2:
            self.area_shape = self.map.set_path(corners, color=AMBER, width=2)
        elif len(corners) == 1:
            self.area_shape = self.map.set_marker(*corners[0], icon=dot_icon(AMBER, 10), icon_anchor="center")

    def set_draw_mode(self, on, text=""):
        pass

    def fit(self, pts):
        if len(pts) >= 2:
            lats, lons = [p[0] for p in pts], [p[1] for p in pts]
            self.map.fit_bounding_box((max(lats), min(lons)), (min(lats), max(lons)))

    def set_plan(self, lines, editable=False, gaps=None, labels=None):
        for p in self.plan_paths:
            p.delete()
        self.plan_paths = []
        gaps = gaps or []
        for i, (p, q) in enumerate(lines):
            self.plan_paths.append(self.map.set_path([p, q], color="#f2cc60", width=2))
            if i + 1 < len(lines):  # gecis (olcum yok); engel varsa dolanma yolu
                g = gaps[i] if i < len(gaps) else None
                self.plan_paths.append(self.map.set_path([tuple(x) for x in g], color="#58a6ff", width=2) if g
                                       else self.map.set_path([q, lines[i + 1][0]], color="#6e7681", width=1))

    ROUTE_COLORS = {"line": "#f2cc60", "turn": "#58a6ff", "detour": "#a5d6ff"}

    def set_route(self, segs, kinds, points, samples, editable=False):
        """Tk haritasinda rota: parcalar turune gore renkli, numarali noktalar (ok ve olcum noktasi yok)."""
        self.set_plan([])
        for (a, b, _, _), k in zip(segs, kinds):
            self.plan_paths.append(self.map.set_path([a, b], color=self.ROUTE_COLORS.get(k, "#8b949e"), width=2))
        for i in range(1, len(segs)):
            if _route_gap(segs[i - 1][1], segs[i][0]):
                self.plan_paths.append(self.map.set_path([segs[i - 1][1], segs[i][0]], color="#6e7681", width=1))
        for p in points:
            self.plan_paths.append(self.map.set_marker(*p["pt"], text=str(p["n"]), text_color="white",
                                                       icon=dot_icon("#f2cc60", 10), icon_anchor="center",
                                                       font=(FONT, 9, "bold")))

    def highlight(self, pts, fit=False, mark=""):
        if getattr(self, "hi_path", None):
            self.hi_path.delete()
            self.hi_path = None
        if len(pts) >= 2:
            self.hi_path = self.map.set_path(list(pts), color="#ffffff", width=6)
        if fit and pts:
            self.fit(pts)

    def set_obstacles(self, items):
        for s in getattr(self, "obs_shapes", []):
            s.delete()
        self.obs_shapes = []
        for lat, lon, r, R in items:
            for rad, col in ((R, AMBER), (r, RED)):
                k = math.cos(math.radians(lat))
                ring = [(lat + math.degrees(rad * math.cos(a) / 6371000.0),
                         lon + math.degrees(rad * math.sin(a) / (6371000.0 * k)))
                        for a in (2 * math.pi * j / 24 for j in range(24))]
                self.obs_shapes.append(self.map.set_polygon(ring, outline_color=col, fill_color=None, border_width=2))

    def sound_add(self, pts):
        for lat, lon, col in pts:
            self.soundings.append(self.map.set_marker(lat, lon, icon=dot_icon(col), icon_anchor="center"))

    def sound_recolor(self, colors):
        for m, col in zip(self.soundings, colors):
            m.change_icon(dot_icon(col))

    def sound_drop(self, n):
        for _ in range(min(n, len(self.soundings))):
            self.soundings.pop(0).delete()

    def sound_clear(self):
        for m in self.soundings:
            m.delete()
        self.soundings = []

    def set_imu(self, lines, polys, text, state, color):
        if getattr(self, "imu_view", None) is None:
            self.imu_view = ImuCanvas(self.map, on_zero=lambda: self.events("imu_zero", None))
            self.imu_view.place(relx=1.0, rely=1.0, x=-10, y=-10, anchor="se")
        self.imu_view.show(lines, polys, text, state, color)

    def poll(self):
        pass

    def close(self):
        pass


class LeafletMapView:
    """Leaflet (WebView2) haritasi: leaflet_map.py ayri surecte calisir, bu cercevenin icine gomulur.
    Komutlar stdin'e JSON satiri olarak gider, olaylar (tik, sag tik, tus) stdout'tan gelir."""

    name = "leaflet"

    def __init__(self, parent, events):
        import queue
        import subprocess
        import sys
        self.events = events
        self.frame = tk.Frame(parent, bg=CARD)
        self.frame.pack(fill="both", expand=True)
        parent.update_idletasks()
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "leaflet_map.py")
        exe = sys.executable
        if exe.lower().endswith("pythonw.exe"):  # pythonw'da da calissin; konsol penceresi acma
            exe = exe[:-len("pythonw.exe")] + "python.exe"
        import tempfile
        # harita surecinin hata/iz ciktisi: %TEMP%\bahr_leaflet.log (her acilista yeniden)
        self._errlog = open(os.path.join(tempfile.gettempdir(), "bahr_leaflet.log"), "w", encoding="utf-8")
        self.proc = subprocess.Popen([exe, script, str(self.frame.winfo_id())], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, stderr=self._errlog, text=True,
                                     encoding="utf-8", bufsize=1, creationflags=subprocess.CREATE_NO_WINDOW)
        self.q = queue.Queue()
        threading.Thread(target=self._reader, daemon=True).start()
        # komutlar ayri is parcacigindan yazilir: harita sureci daha acilmadan buyuk bir plan (rota + olcum
        # noktalari) yollaninca boru doluyor ve write() Tk'yi donduruyordu (2026-12-06, calisma acilisi)
        self.outq = queue.Queue()
        threading.Thread(target=self._writer, daemon=True).start()
        self.ready = False
        self.note = tk.Label(self.frame, text="Leaflet haritası açılıyor…", fg=MUTED, bg=CARD, font=(FONT, 10))
        self.note.place(relx=0.5, rely=0.5, anchor="center")

    def _reader(self):
        for line in self.proc.stdout:
            try:
                self.q.put(json.loads(line))
            except ValueError:
                pass
        self.q.put({"type": "exit"})

    def _send(self, cmd, **kw):
        kw["cmd"] = cmd
        self.outq.put(json.dumps(kw) + "\n")

    def _writer(self):
        while True:
            line = self.outq.get()
            if line is None:
                return
            try:
                self.proc.stdin.write(line)
                self.proc.stdin.flush()
            except (OSError, ValueError):
                return  # harita sureci kapanmis; poll() bunu gosterir

    def poll(self):
        import queue
        while True:
            try:
                ev = self.q.get_nowait()
            except queue.Empty:
                return
            t = ev.get("type")
            if t == "ready":
                self.ready = True
                self.note.place_forget()
            elif t in ("click", "goto", "home"):
                self.events(t, (ev["lat"], ev["lon"]))
            elif t == "key":
                self.events("key", ev["key"])
            elif t == "imu_zero":
                self.events("imu_zero", None)
            elif t in ("corner_move", "corner_insert", "corner_delete", "lane_move", "draw_done", "obstacle_delete"):
                self.events("edit", ev)  # plan duzenleme (MissionPanel._on_map_edit)
            elif t == "log":
                self.logs = (getattr(self, "logs", []) + [ev.get("msg")])[-50:]
            elif t == "error":
                self.note.configure(text=f"⚠ {ev.get('msg')} · --map tk ile aç", fg=RED)
                self.note.place(relx=0.5, rely=0.5, anchor="center")
            elif t == "exit":
                self.note.configure(text="⚠ Leaflet haritası kapandı · arayüzü yeniden aç ya da --map tk", fg=RED)
                self.note.place(relx=0.5, rely=0.5, anchor="center")

    def set_view(self, lat, lon, zoom=None):
        self._send("view", lat=lat, lon=lon, zoom=zoom)

    def set_boat(self, lat, lon, hdg, src):
        self._send("boat", lat=lat, lon=lon, hdg=None if hdg is None else round(hdg, 1), src=src)

    def track_add(self, pt):
        self._send("track_add", lat=pt[0], lon=pt[1])

    def track_clear(self):
        self._send("track_clear")

    def set_goto(self, pt):
        self._send("goto", pt=list(pt) if pt else None)

    def set_home(self, pt):
        self._send("home", pt=list(pt))

    def set_goto_line(self, a, b):
        self._send("goto_line", a=list(a) if a and b else None, b=list(b) if a and b else None)

    can_edit = True

    def set_area(self, corners, editable=False, drawing=False):
        self._send("area", corners=[list(c) for c in corners], editable=editable, drawing=drawing)

    def set_plan(self, lines, editable=False, gaps=None, labels=None):
        self._send("plan", lines=[[list(p), list(q)] for p, q in lines], editable=editable,
                   gaps=[[list(x) for x in g] if g else None for g in (gaps or [])], labels=labels)

    def set_obstacles(self, items):
        self._send("obstacles", list=[[lat, lon, r, round(R, 2)] for lat, lon, r, R in items])

    def set_route(self, segs, kinds, points, samples, editable=False):
        self._send("route", segs=[[list(a), list(b), k, lane] for (a, b, _, lane), k in zip(segs, kinds)],
                   points=[[p["pt"][0], p["pt"][1], p["n"], p["lane"], p["what"]] for p in points],
                   samples=[[round(s[0], 8), round(s[1], 8)] for s in samples], editable=editable)

    def highlight(self, pts, fit=False, mark=""):
        self._send("highlight", pts=[list(p) for p in pts], fit=fit, mark=mark)

    def set_draw_mode(self, on, text=""):
        self._send("draw_mode", on=on, text=text)

    def fit(self, pts):
        self._send("fit", pts=[list(p) for p in pts])

    def sound_add(self, pts):
        self._send("sound_add", pts=[[lat, lon, col] for lat, lon, col in pts])

    def sound_recolor(self, colors):
        self._send("sound_recolor", colors=colors)

    def sound_drop(self, n):
        self._send("sound_drop", n=n)

    def sound_clear(self):
        self._send("sound_clear")

    def set_imu(self, lines, polys, text, state, color):
        self._send("imu3d", w=IMU_W, h=IMU_H, lines=[[round(v, 1) for v in ln] for ln in lines],
                   polys=[[[round(v, 1) for v in pts], col] for pts, col in polys], text=text, state=state,
                   color=color)

    def close(self):
        self.outq.put(None)
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=2)
        except Exception:
            self.proc.kill()


class MapPanel(tk.Frame):
    """Uydu goruntusu uzerinde tekne konumu (GNSS), yon oku, iz, hedef, gorev cizimleri.
    Cizim isini bir harita gorunumu yapar: TkMapView (varsayilan) ya da LeafletMapView (--map leaflet)."""

    UPDATE_HZ = 5

    def __init__(self, master, head, backend="tk"):
        super().__init__(master, bg=CARD)
        self.status = tk.Label(head, text="", fg=MUTED, bg=CARD, font=(FONT, 9))
        self.status.pack(side="left", padx=12)
        self.follow = tk.BooleanVar(value=True)
        button(head, "İzi temizle", self.clear_track, height=26, size=10).pack(side="right")
        ctk.CTkSwitch(head, text="Tekneyi takip et", variable=self.follow, onvalue=True, offvalue=False,
                      font=(FONT, 11), text_color=FG, progress_color=BLUE, button_color="#ffffff",
                      fg_color="#30363d").pack(side="right", padx=12)

        # "Buraya git" kontrolleri Gorevler kartinda; build_goto_controls ile kurulur
        self.on_goto_selected = None  # sag tikla hedef secilince (App menuyu "Buraya git"e cevirir)
        self.on_left_click = None     # gorev: sol tik kose ekler (MissionPanel baglar)
        self.on_key = None            # Leaflet odaktayken basilan tus (App: Bosluk = DISARM)
        self.on_home = None           # sag tik -> "Ev noktası yap" (App: RTL hedefi)
        self.on_plan_edit = None      # Leaflet'te kose/hat surukleme, cizimi bitirme (MissionPanel baglar)
        self.home = None
        self.goto = None          # (lat, lon) secilen hedef
        self.nav_on = False       # GIT basildi, Pi'ye hedef gonderiliyor
        self.nav_id = None
        self._boat_pos = None
        self._boat_t, self._fix_type = -1e9, None
        self.track = []
        self._next_update = self._next_track = 0.0
        self._zoomed_to_boat = False
        self.soundings = []           # [derinlik] (cizim sirasiyla)
        self.depth_range = None
        self.imu_yaw_ref, self._imu_last, self._imu_key, self._next_imu = None, None, None, 0.0
        self.legend = tk.Canvas(head, width=190, height=22, bg=CARD, highlightthickness=0)
        self.view = None
        if backend == "leaflet":
            import importlib.util
            if importlib.util.find_spec("webview") is None:  # pywebview yoksa eski haritaya dus
                print("[harita] pywebview kurulu degil; Tk haritasi kullaniliyor", file=sys.stderr)
                backend = "tk"
        try:
            self.view = (LeafletMapView if backend == "leaflet" else TkMapView)(self, self._on_view_event)
        except ImportError as e:
            tk.Label(self, text=f"Harita açılamadı: {e}", fg=RED, bg=CARD).pack(expand=True)

    def _on_view_event(self, kind, data):
        if kind == "goto":
            self.set_goto(data)
        elif kind == "click" and self.on_left_click:
            self.on_left_click(data)
        elif kind == "key" and self.on_key:
            self.on_key(data)
        elif kind == "home" and self.on_home:
            self.on_home(data)
        elif kind == "edit" and self.on_plan_edit:
            self.on_plan_edit(data)
        elif kind == "imu_zero":  # 3B tekneye cift tik: yonu sifirla
            if self._imu_last:
                self.imu_yaw_ref = self._imu_last["yaw"]
            self._imu_key = None

    def update_imu(self, imu, linked):
        """Haritanin sag alt kosesindeki kucuk 3B tekne (BNO086). Yalniz degisince, en cok 10 Hz cizilir."""
        if self.view is None:
            return
        now = time.monotonic()
        if now < self._next_imu:
            return
        self._next_imu = now + 0.1
        if imu and imu.get("age", 1e9) < 1e6:
            self._imu_last = imu
            yaw = (imu["yaw"] - (self.imu_yaw_ref or 0) + 180) % 360 - 180
            angles = (yaw, imu["pitch"], imu["roll"])
            text = f"Y {yaw:+4.0f}°  P {imu['pitch']:+.1f}°  R {imu['roll']:+.1f}°"
            if imu["age"] > 0.5:
                state, color = f"⚠ IMU eski {imu['age']:.0f} s", RED
            else:
                state, color = ("IMU · yön sıfırlı" if self.imu_yaw_ref is not None else "IMU"), GREEN
        else:
            angles, text = (0.0, 0.0, 0.0), "Y —  P —  R —"
            state, color = (("IMU kapalı" if not imu else "IMU veri bekliyor"), AMBER) if linked else \
                ("Pi'ye bağlı değil", MUTED)
        key = (tuple(round(a * 2) for a in angles), text, state)
        if key == self._imu_key:
            return
        self._imu_key = key
        lines, polys = boat_scene(IMU_W, IMU_H, *angles)
        self.view.set_imu(lines, polys, text, state, color)

    @property
    def can_edit(self):
        return bool(self.view and self.view.can_edit)

    def set_draw_mode(self, on, text=""):
        if self.view:
            self.view.set_draw_mode(on, text)
        if on:
            self.follow.set(False)  # cizerken harita tekneye kaymasin

    def fit(self, pts):
        if self.view and pts:
            self.follow.set(False)
            self.view.fit(pts)

    def set_home(self, pt):
        self.home = pt
        if self.view:
            self.view.set_home(pt)
            if self.goto:  # hedef eve esitse HEDEF isareti EV'in ustune binmesin
                self.view.set_goto(None if self.goto == self.home else self.goto)

    def close(self):
        if self.view:
            self.view.close()

    # --- gorev cizimleri ---
    def draw_area(self, corners, editable=False, drawing=False):
        if self.view:
            self.view.set_area(corners, editable, drawing)

    def draw_plan(self, lines, editable=False, gaps=None, labels=None):
        if self.view:
            self.view.set_plan(lines, editable, gaps, labels)

    def draw_obstacles(self, items):
        """items: [(lat, lon, r_ic, r_dis)]"""
        if self.view:
            self.view.set_obstacles(items)

    def draw_route(self, plan, editable=False):
        """Gorev rotasi (bahr-gcs gibi): parcalar turune gore, yon oklari, numarali noktalar, olcum noktalari."""
        if self.view:
            self.view.set_route(plan["segments"], plan["kinds"], plan["route"], plan.get("samples") or [], editable)

    def highlight(self, pts, fit=False, mark=""):
        if self.view:
            self.view.highlight(pts, fit, mark)

    def boat_fix(self, max_age=2.0):
        """Teknenin son GNSS konumu ve fix turu (engel isaretlemek icin) ya da None (eski / yok)."""
        if self._boat_pos is None or time.monotonic() - self._boat_t > max_age:
            return None
        return self._boat_pos, self._fix_type

    def add_soundings(self, points):
        """Yeni olcumleri derinlige gore renkli nokta olarak ciz; aralik genislerse eskileri yeniden boya."""
        if self.view is None:
            return
        new, grew = [], False
        for p in points:
            d = p.get("depth_corr_m") if p.get("depth_corr_m") is not None else p.get("depth_m")
            if d is None:
                continue
            lo, hi = self.depth_range or (d, d)
            grew = grew or d < lo or d > hi
            self.depth_range = (min(lo, d), max(hi, d))
            self.soundings.append(d)
            new.append((p["lat"], p["lon"], depth_color(d, *self.depth_range)))
        if not new:
            return
        self.view.sound_add(new)
        extra = len(self.soundings) - 3000  # cok noktada harita yavaslar; tamami CSV'de
        if extra > 0:
            self.soundings = self.soundings[extra:]
            self.view.sound_drop(extra)
        if grew:
            self.view.sound_recolor([depth_color(d, *self.depth_range) for d in self.soundings])
        self._draw_legend()

    def clear_soundings(self):
        if self.view:
            self.view.sound_clear()
        self.soundings, self.depth_range = [], None
        self.legend.pack_forget()

    def _draw_legend(self):
        lo, hi = self.depth_range
        c = self.legend
        if not c.winfo_ismapped():
            c.pack(side="left", padx=(8, 0))
        c.delete("all")
        c.create_text(2, 11, text=f"{lo:.1f} m", fill=FG, anchor="w", font=(FONT, 8, "bold"))
        n = len(DEPTH_COLORS)
        for i, col in enumerate(DEPTH_COLORS):
            c.create_rectangle(44 + i * 11, 5, 44 + (i + 1) * 11, 17, fill=col, outline="")
        c.create_text(44 + n * 11 + 4, 11, text=f"{hi:.1f} m", fill=FG, anchor="w", font=(FONT, 8, "bold"))

    # --- go to ---
    def build_goto_controls(self, parent):
        """Gorevler kartindaki 'Buraya git' bolumu."""
        self.goto_lbl = tk.Label(parent, text="Haritada sağ tık → “Buraya git” ile hedef seç", fg=MUTED,
                                 bg=CARD, font=(FONT, 10), anchor="w", justify="left", wraplength=RIGHT_W - 110)
        self.goto_lbl.pack(fill="x")
        row = tk.Frame(parent, bg=CARD)
        row.pack(fill="x", pady=(8, 0))
        self.cruise = tk.IntVar(value=30)
        tk.Label(row, text="Seyir gazı", fg=MUTED, bg=CARD, font=(FONT, 9)).pack(side="left")
        self.cruise_lbl = tk.Label(row, text="%30", fg=FG, bg=CARD, font=(FONT, 10, "bold"), width=4)
        self.cruise_lbl.pack(side="right")
        ctk.CTkSlider(row, from_=10, to=80, number_of_steps=14, variable=self.cruise, width=170,
                      progress_color=BLUE, button_color="#ffffff", button_hover_color="#cfe1ff",
                      command=lambda v: self.cruise_lbl.configure(text=f"%{int(v)}")).pack(side="right", padx=6)
        btns = tk.Frame(parent, bg=CARD)
        btns.pack(fill="x", pady=(10, 0))
        btns.columnconfigure((0, 1), weight=1, uniform="g")
        self.go_btn = button(btns, "GİT", self.start_nav, height=36, size=12)
        set_button(self.go_btn, state="disabled")
        self.go_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))
        button(btns, "DUR", self.stop_nav, kind="danger", height=36, size=12).grid(row=0, column=1, sticky="ew",
                                                                                  padx=(4, 0))
        self.nav_lbl = tk.Label(parent, text="", fg=MUTED, bg=CARD, font=(MONO, 9), anchor="w", justify="left",
                                wraplength=RIGHT_W - 110)
        self.nav_lbl.pack(fill="x", pady=(6, 0))

    def set_goto(self, coords):
        if self.nav_on:
            self.stop_nav()
        self.goto = (float(coords[0]), float(coords[1]))
        if self.view:  # RTL: hedef ev noktasiysa yalnizca EV isareti gorunur
            self.view.set_goto(None if self.goto == self.home else self.goto)
        self.goto_lbl.configure(text=f"Hedef: {self.goto[0]:.6f}°, {self.goto[1]:.6f}°", fg=FG)
        set_button(self.go_btn, kind="success", state="normal")
        self._draw_goto_line()
        if self.on_goto_selected:
            self.on_goto_selected()

    def start_nav(self):
        if not self.goto:
            return
        self.nav_on = True
        self.nav_id = uuid.uuid4().hex[:8]
        set_button(self.go_btn, text="GİDİYOR", kind="primary")

    def stop_nav(self, reason=""):
        self.nav_on = False
        set_button(self.go_btn, text="GİT", kind="success" if self.goto else "neutral",
                   state="normal" if self.goto else "disabled")
        if reason:
            self.nav_lbl.configure(text=reason, fg=AMBER)

    def nav_request(self):
        """Pi'ye gonderilecek hedef ya da None."""
        if not (self.nav_on and self.goto):
            return None
        return {"id": self.nav_id, "lat": self.goto[0], "lon": self.goto[1],
                "cruise": max(0.1, min(0.8, self.cruise.get() / 100.0))}

    def update_nav(self, nav, armed):
        """Pi'nin navigasyon durumunu goster; bizim hedefimiz bittiyse gondermeyi kes."""
        if not self.nav_on:
            return
        if not armed:
            self.nav_lbl.configure(text="GİT için önce ARM", fg=AMBER)
            return
        if not nav or nav.get("id") != self.nav_id:
            self.nav_lbl.configure(text="hedef gönderiliyor…", fg=MUTED)
            return
        state = nav.get("state", "")
        if nav.get("active"):
            if "dist" in nav:
                self.nav_lbl.configure(
                    text=f"otomatik · kalan {nav['dist']:.1f} m · kerteriz {nav['bearing']:.0f}°\n"
                         f"burun {nav['heading']:.0f}° · fark {nav['err']:+.0f}° · gaz %{nav['thr'] * 100:.0f}",
                    fg=GREEN)
            else:
                self.nav_lbl.configure(text=f"otomatik · {state}", fg=AMBER)
        else:  # vardi / iptal / reddedildi / durduruldu
            self.stop_nav(f"son durum: {state}")
            if state == "vardı":
                self.nav_lbl.configure(fg=GREEN)

    def _draw_goto_line(self):
        if self.view:
            self.view.set_goto_line(self._boat_pos, self.goto)

    def clear_track(self):
        self.track = []
        if self.view:
            self.view.track_clear()

    def update_map(self, gnss, heading=None):
        if self.view is None:
            return
        self.view.poll()
        if time.monotonic() < self._next_update:
            return
        now = time.monotonic()
        self._next_update = now + 1.0 / self.UPDATE_HZ
        p = gnss.get("pos") if gnss else None
        if not p or p["type"] == "NONE":
            self.status.configure(text="konum yok (GNSS fix bekleniyor)", fg=MUTED)
            return
        lat, lon = p["lat"], p["lon"]
        self._boat_pos = (lat, lon)
        self._boat_t, self._fix_type = now, p["type"]
        self._draw_goto_line()
        # burun yonu Pi'den hazir gelir (anten duzeltmesi uygulanmis; navigasyonla ayni deger)
        hdg = heading["deg"] if heading else None
        src = heading["src"] if heading else None
        std = heading.get("std") if heading else None
        src_txt = {"gnss": "GNSS+IMU" if std is not None else "GNSS",
                   "ins": "GNSS yok, IMU ile sürdürülüyor",
                   "imu": "IMU pusulası, doğrulanmadı"}.get(src)
        if std is not None:
            src_txt += f" ±{std:.1f}°"
        self.status.configure(
            text=f"{lat:.6f}°, {lon:.6f}° · " + (f"burun {hdg:.0f}° ({src_txt})" if hdg is not None else "yön yok"),
            fg=AMBER if src == "ins" else FG)
        self.view.set_boat(lat, lon, hdg, src)

        if now >= self._next_track:  # iz saniyede bir guncellenir
            self._next_track = now + 1.0
            if not self.track or self.track[-1] != (lat, lon):
                self.track.append((lat, lon))
                self.track = self.track[-5000:]
                self.view.track_add((lat, lon))
            if self.follow.get():
                self.view.set_view(lat, lon, None if self._zoomed_to_boat else 19)
                self._zoomed_to_boat = True


DEPTH_COLORS = ["#fde725", "#b5de2b", "#6ece58", "#35b779", "#1f9e89", "#26828e", "#31688e", "#3e4989",
                "#482878"]  # viridis: sig (sari) -> derin (mor)


def depth_color(d, lo, hi):
    if hi - lo < 0.05:
        return DEPTH_COLORS[len(DEPTH_COLORS) // 2]
    k = (d - lo) / (hi - lo)
    return DEPTH_COLORS[max(0, min(len(DEPTH_COLORS) - 1, int(k * len(DEPTH_COLORS))))]


SURVEY_SPEED_AT_30 = 0.56  # m/s, %30 seyir gazinda sahada olculen (2026-11-05)
SURVEY_TURN_EXTRA_S = 5.0  # hat sonu donusunde duz gidise gore ek sure


PLANS_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "plans"))
DRAW_HINT = ('Köşe eklemek için haritaya tıkla <span class="key">çift tık · ilk köşe · Esc = bitir</span>')


class MissionPanel(tk.Frame):
    """Alan taramasi (bahr-gcs Plan sekmesinden uyarlandi): alani haritada ciz ve surukleyerek duzenle,
    ayarlar degisince plan aninda yeniden cizilir, ozet kutucuklari, plani kaydet/ac, rota listesi + CSV,
    gorevde ilerleme (hat x/N, kalan yol, tahmini bitis). Gorev tanimi Pi'ye yalnizca Baslat'ta gider
    (Pi her gorev tanimi icin yeni bir olcum CSV'si acar; canli duzenleme yuzlerce bos dosya birakmasin)."""

    PARAMS = (("spacing", "Hat aralığı (m)", "5"), ("sample", "Ölçüm aralığı (m)", "1"),
              ("cruise", "Seyir gazı (%)", "30"), ("bearing", "Hat yönü (°)", "oto"),
              ("turn", "Dönüş yarıçapı (m)", "2.5"))   # 0 = hat sonunda yerinde don (eski davranis)

    def __init__(self, master, head, map_panel, link):
        super().__init__(master, bg=CARD)
        self.map, self.link = map_panel, link
        self.state_lbl = tk.Label(head, text="", fg=MUTED, bg=CARD, font=(FONT, 9, "bold"))
        self.state_lbl.pack(side="right")

        # --- engeller: tekneyle samandiranin / fiskiyenin yanina git, isaretle; plan bolgelere girmez ---
        ob = ctk.CTkFrame(self, fg_color=CARD2, corner_radius=8)
        ob.pack(fill="x", pady=(0, 8))
        top = tk.Frame(ob, bg=CARD2)
        top.pack(fill="x", padx=8, pady=(6, 2))
        tk.Label(top, text="ENGELLER", fg=MUTED, bg=CARD2, font=(FONT, 7, "bold")).pack(side="left")
        self.obs_lbl = tk.Label(top, text="yok", fg=MUTED, bg=CARD2, font=(FONT, 9))
        self.obs_lbl.pack(side="right")
        r1 = tk.Frame(ob, bg=CARD2)
        r1.pack(fill="x", padx=8)
        self.obs_r = tk.StringVar(value="2 m")
        ctk.CTkSegmentedButton(r1, values=["1 m", "2 m", "3 m"], variable=self.obs_r, height=26, width=110,
                               font=(FONT, 10, "bold"), selected_color=BLUE, fg_color=CARD,
                               unselected_color=CARD).pack(side="right")
        button(r1, "⚑  Teknenin yerini işaretle", self.mark_obstacle, height=26, size=10).pack(
            side="left", fill="x", expand=True, padx=(0, 6))
        r2 = tk.Frame(ob, bg=CARD2)
        r2.pack(fill="x", padx=8, pady=(4, 6))
        r2.columnconfigure((0, 1), weight=1, uniform="o")
        button(r2, "Son engeli sil", self.undo_obstacle, height=24, size=9).grid(row=0, column=0, sticky="ew",
                                                                                padx=(0, 3))
        button(r2, "Tümünü sil", self.clear_obstacles, height=24, size=9).grid(row=0, column=1, sticky="ew",
                                                                              padx=(3, 0))
        self.obstacles = []        # [(lat, lon, r, gnss_payi, fix)]

        row = tk.Frame(self, bg=CARD)
        row.pack(fill="x")
        row.columnconfigure((0, 1), weight=1, uniform="m")
        self.plan_btn = button(row, "✏  Alanı çiz", self.toggle_planning, height=30, size=11)
        self.plan_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))
        button(row, "Temizle", self.clear, height=30, size=11).grid(row=0, column=1, sticky="ew", padx=(4, 0))
        self.info = tk.Label(self, text="", fg=MUTED, bg=CARD, font=(FONT, 9), anchor="w", justify="left",
                             wraplength=RIGHT_W - 110)
        self.info.pack(fill="x", pady=(6, 4))

        form = tk.Frame(self, bg=CARD)
        form.pack(fill="x")
        self.vars = {}
        self._quiet = False  # dosyadan acarken her alan icin ayri yeniden cizim olmasin
        for i, (key, label, default) in enumerate(self.PARAMS):
            tk.Label(form, text=label, fg=MUTED, bg=CARD, font=(FONT, 9)).grid(row=i // 2 * 2, column=i % 2,
                                                                           sticky="w", padx=(0, 8))
            v = tk.StringVar(value=default)
            ctk.CTkEntry(form, textvariable=v, width=140, height=28, fg_color=CARD2, border_color=BORDER,
                         text_color=FG, font=(FONT, 11)).grid(row=i // 2 * 2 + 1, column=i % 2, sticky="w",
                                                              padx=(0, 8), pady=(0, 4))
            v.trace_add("write", self._params_changed)
            self.vars[key] = v

        tiles = tk.Frame(self, bg=CARD)
        tiles.pack(fill="x", pady=(4, 6))
        tiles.columnconfigure((0, 1, 2), weight=1, uniform="t")
        self.tiles = {}
        for i, (key, cap) in enumerate((("area", "ALAN"), ("length", "YOL"), ("time", "SÜRE"),
                                        ("lines", "HAT"), ("samples", "ÖLÇÜM"), ("bearing", "HAT YÖNÜ"))):
            t = ctk.CTkFrame(tiles, fg_color=CARD2, corner_radius=8)
            t.grid(row=i // 3, column=i % 3, sticky="ew", padx=(0 if i % 3 == 0 else 3, 0), pady=(0, 3))
            tk.Label(t, text=cap, fg=MUTED, bg=CARD2, font=(FONT, 7, "bold")).pack(anchor="w", padx=8, pady=(5, 0))
            v = tk.Label(t, text="—", fg=FG, bg=CARD2, font=(FONT, 11, "bold"))
            v.pack(anchor="w", padx=8, pady=(0, 5))
            self.tiles[key] = v
        self.turn_warn = tk.Label(self, text="", fg=AMBER, bg=CARD, font=(FONT, 9), anchor="w", justify="left",
                                  wraplength=RIGHT_W - 110)

        files = tk.Frame(self, bg=CARD)
        self._files_row = files
        files.pack(fill="x", pady=(0, 6))
        files.columnconfigure((0, 1, 2), weight=1, uniform="f")
        button(files, "Kaydet", self.save_plan, height=26, size=10).grid(row=0, column=0, sticky="ew", padx=(0, 3))
        button(files, "Aç", self.open_plan, height=26, size=10).grid(row=0, column=1, sticky="ew", padx=3)
        button(files, "Rota listesi", self.show_route_list, height=26, size=10).grid(row=0, column=2, sticky="ew",
                                                                                     padx=(3, 0))

        run_row = tk.Frame(self, bg=CARD)
        run_row.pack(fill="x")
        run_row.columnconfigure((0, 1), weight=1, uniform="r")
        self.run_btn = button(run_row, "Başlat", self.toggle_run, kind="success", height=36, size=12)
        set_button(self.run_btn, kind="neutral", state="disabled")
        self.run_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))
        button(run_row, "İptal", self.cancel, kind="danger", height=36, size=12).grid(row=0, column=1,
                                                                                  sticky="ew", padx=(4, 0))
        # 2026-12-06 saha: tekne samandira halatina takildi; elle kurtardiktan sonra haritada secilen yerden devam
        self.pick_btn = button(self, "◎  Devam noktası seç (haritada)", self.toggle_pick, height=28, size=10)
        set_button(self.pick_btn, state="disabled")
        self.pick_btn.pack(fill="x", pady=(6, 0))
        self.progress = tk.Label(self, text="", fg=MUTED, bg=CARD, font=(MONO, 9), anchor="w", justify="left",
                                 wraplength=RIGHT_W - 110)
        self.progress.pack(fill="x", pady=(6, 0))

        # --- adim adim gorev (tikla: haritada goster; gorevde o anki adim vurgulanir) ---
        # en altta: ekran kisaysa yalniz liste kisalir, Baslat/Iptal her zaman gorunur
        # (2026-12-06: liste ustteyken 1080p ekranda Baslat satiri pencere disina itiliyordu)
        sh = tk.Frame(self, bg=CARD)
        sh.pack(fill="x", pady=(8, 2))
        self.steps_title = tk.Label(sh, text="ADIMLAR", fg=MUTED, bg=CARD, font=(FONT, 7, "bold"))
        self.steps_title.pack(side="left")
        tk.Label(sh, text="tıkla: haritada göster", fg=MUTED, bg=CARD, font=(FONT, 8)).pack(side="right")
        self.steps_box = ctk.CTkScrollableFrame(self, height=120, fg_color=CARD2, corner_radius=8,
                                                scrollbar_button_color=BORDER)
        self.steps_box.pack(fill="both", expand=True, pady=(0, 2))
        self.step_rows = []
        self._cur_step = None

        self.planning = False      # kose ekleme (cizim) modu
        self.corners = []
        self.plan = None
        self.sample = self.cruise = None
        self.mission_id = None     # Baslat'ta atanir
        self.running = False
        self.loaded = False
        self._dirty = False        # plan, Pi'deki gorevden farkli (sonraki Baslat yeni gorev)
        self._edited = False       # hat uclari elle tasindi
        self._last_def_send = 0.0
        self._regen_job = None
        self._route_win = None
        map_panel.on_left_click = self._map_click
        self.on_plan_changed = lambda: None   # App: calisma aciksa plani kaydeder
        self.on_new_run = lambda run_id: None  # App: yeni olcum seferi (Baslat ile yeni gorev id)
        self.picking = False       # 'devam noktasi sec' modu: haritadaki tik rotada nokta secer
        self._resume = None        # (parca 0.., ilerleme m, istek id, nokta): Pi onaylayana kadar yollanir
        self._pick_ui = None
        map_panel.on_plan_edit = self._on_map_edit
        self._idle_hint()

    # --- yardimcilar ---
    @property
    def _editable(self):
        return self.map.can_edit and not self.running

    def _idle_hint(self):
        if self.map.can_edit:
            txt = "“Alanı çiz” → haritada köşelere tıkla → çift tık. Sonra köşeleri ve hat uçlarını sürükle, " \
                  "kenar ortasını sürükleyince köşe eklenir, köşeye sağ tık siler."
        else:
            txt = "“Alanı çiz” → haritada köşelere tıkla → “Bitir”. (Sürükleyerek düzenleme Leaflet haritada.)"
        self.info.configure(text=txt, fg=MUTED)

    def _redraw(self):
        self.on_plan_changed()  # calisma aciksa plani (gecikmeli) kaydet
        self.map.draw_area(self.corners, editable=self._editable, drawing=self.planning)
        if not self.plan:
            self.map.draw_plan([], editable=False)
            self._render_steps()
            return
        # bahr-gcs gibi: tek rota cizgisi, turune gore renk, yon oklari, numarali noktalar, olcum noktalari
        self.map.draw_route(self.plan, editable=self._editable)
        self._render_steps()

    # --- adim adim liste ---
    STEP_ICON = {"start": "▶", "line": "≡", "turn": "↶", "detour": "⤳", "transit": "→", "end": "■"}
    STEP_COLOR = {"line": "#f2cc60", "turn": "#58a6ff", "detour": "#a5d6ff"}

    def _render_steps(self):
        for w in self.step_rows:
            w.destroy()
        self.step_rows, self._cur_step = [], None
        steps = (self.plan or {}).get("steps") or []
        self.steps_title.configure(text=f"ADIMLAR ({len(steps)})" if steps else "ADIMLAR")
        for i, s in enumerate(steps):
            dist = f" · {s['length_m']:.0f} m" if s["length_m"] >= 0.5 else ""
            row = tk.Label(self.steps_box, text=f"{s['n']:>2}. {self.STEP_ICON.get(s['kind'], '·')} {s['text']}{dist}",
                           fg=self.STEP_COLOR.get(s["kind"], FG), bg=CARD2, font=(FONT, 9), anchor="w",
                           justify="left", wraplength=RIGHT_W - 140, cursor="hand2")
            row.pack(fill="x", padx=4, pady=1)
            row.bind("<Button-1>", lambda e, k=i: self._step_clicked(k))
            self.step_rows.append(row)

    def show_step(self, k, fit=True):
        """Adimi listede vurgula ve haritada goster."""
        steps = (self.plan or {}).get("steps") or []
        if not 0 <= k < len(steps):
            return
        if self._cur_step is not None and self._cur_step < len(self.step_rows):
            self.step_rows[self._cur_step].configure(bg=CARD2)
        self.step_rows[k].configure(bg="#1f3b63")
        self._cur_step = k
        try:  # liste kisa: o anki adim gorunsun (bir onceki de ustte kalsin)
            self.steps_box._parent_canvas.yview_moveto(max(0.0, (k - 1) / max(1, len(steps))))
        except (AttributeError, tk.TclError):
            pass
        self.map.highlight(steps[k]["pts"], fit=fit)

    # --- engeller ---
    def _obs_for_plan(self):
        """Planlayici/Pi bicimi: (lat, lon, r, gnss_payi)."""
        return [(o[0], o[1], o[2], o[3]) for o in self.obstacles]

    def obstacles_id(self):
        import hashlib
        return hashlib.md5(json.dumps(self._obs_for_plan()).encode()).hexdigest()[:12]

    def _obstacles_changed(self, msg):
        from survey_plan import zone_radius
        self.map.draw_obstacles([(o[0], o[1], o[2], zone_radius(o)) for o in self._obs_for_plan()])
        n = len(self.obstacles)
        self.obs_lbl.configure(text=f"{n} engel" if n else "yok", fg=FG if n else MUTED)
        if msg:
            self.info.configure(text=msg, fg=FG)
        self.on_plan_changed()
        if len(self.corners) >= 3 and not self.planning and not self.running:
            self.regenerate()  # plan engellere gore yeniden

    def mark_obstacle(self):
        from survey_plan import gnss_margin
        if self.running:
            self.info.configure(text="⚠ Görev sürerken engel eklenemez (önce duraklat).", fg=AMBER)
            return
        bf = self.map.boat_fix()
        if bf is None:
            self.info.configure(text="⚠ Teknenin GNSS konumu yok; engel işaretlenemedi.", fg=AMBER)
            return
        (lat, lon), fix = bf
        r = float(self.obs_r.get().split()[0])
        pay = gnss_margin(fix)
        self.obstacles.append((lat, lon, r, pay, fix))
        label, _ = FIX_NAMES.get(fix, (fix, None))
        self._obstacles_changed(f"Engel {len(self.obstacles)} işaretlendi: {r:g} m + GNSS payı {pay:g} m ({label}). "
                                "Plan bu bölgeye girmez.")

    def undo_obstacle(self):
        if self.obstacles and not self.running:
            self.obstacles.pop()
            self._obstacles_changed("Son engel silindi.")

    def clear_obstacles(self):
        if self.obstacles and not self.running:
            self.obstacles = []
            self._obstacles_changed("Tüm engeller silindi.")

    def obstacles_def(self):
        """Pi'ye gonderilecek engel listesi mesaji."""
        return {"type": "obstacles_def", "id": self.obstacles_id(),
                "obs": [[round(o[0], 8), round(o[1], 8), o[2], o[3]] for o in self.obstacles]}

    def _num(self, key, lo, hi):
        name = dict((k, n) for k, n, _ in self.PARAMS)[key].split(" (")[0]
        try:
            v = float(self.vars[key].get().replace(",", "."))
        except ValueError:
            raise ValueError(f"{name} sayı olmalı")
        if not lo <= v <= hi:
            raise ValueError(f"{name} {lo:g}–{hi:g} aralığında olmalı")
        return v

    def _speed(self):
        # 2026-11-05 sahada %30 gazda 0.54-0.58 m/s; diger gazlar icin dogrusal varsayim
        return SURVEY_SPEED_AT_30 * (self.cruise or 0.3) / 0.3

    def _eta_s(self, metres, turns):
        return metres / self._speed() + max(0, turns) * SURVEY_TURN_EXTRA_S

    # --- cizim ---
    def toggle_planning(self):
        if self.running:
            return
        if not self.planning:  # yeni cizim: eski alan ve plan silinir
            self.planning, self.corners, self.plan, self._edited = True, [], None, False
            self._dirty = True
            set_button(self.plan_btn, text="✓  Bitir", kind="primary")
            set_button(self.run_btn, text="Başlat", kind="neutral", state="disabled")
            self.map.set_draw_mode(True, DRAW_HINT)
            self.info.configure(text="Haritada alanın köşelerine sırayla tıkla. Bitirmek için çift tık, ilk köşeye "
                                     "tık, Esc ya da “Bitir”.", fg=FG)
            self._render_tiles()
            self._redraw()
            return
        # bitir: cift tik ayni noktaya iki kose daha ekler; 0.5 m'den yakin ardisik koseleri birlestir
        from survey_plan import _dist_m
        dedup = []
        for c in self.corners:
            if not dedup or _dist_m(dedup[-1], c) > 0.5:
                dedup.append(c)
        if len(dedup) > 3 and _dist_m(dedup[0], dedup[-1]) < 0.5:
            dedup.pop()
        self.corners = dedup
        self.planning = False
        self.map.set_draw_mode(False)
        set_button(self.plan_btn, text="✏  Yeniden çiz", kind="neutral")
        if len(self.corners) < 3:
            self.corners = []
            self.info.configure(text="⚠ En az 3 köşe gerekli; “Alanı çiz” ile yeniden dene.", fg=AMBER)
            set_button(self.plan_btn, text="✏  Alanı çiz", kind="neutral")
            self._redraw()
            return
        self.regenerate(fit=True)

    # --- buradan devam: duraklatilmis gorevde haritada rotaya tikla ---
    PICK_MAX_M = 15.0  # rotaya bundan uzak tik kabul edilmez

    def _can_pick(self):
        return bool(self.plan and self.mission_id and self.loaded and not self.running and not self.planning
                    and not self._dirty)

    def _update_pick_btn(self):
        ok = self._can_pick()
        if not ok and self.picking:
            self._stop_pick()
        ui = (ok, self.picking)
        if ui != self._pick_ui:
            self._pick_ui = ui
            set_button(self.pick_btn, text="Seçimi bırak" if self.picking else "◎  Devam noktası seç (haritada)",
                       kind="primary" if self.picking else "neutral", state="normal" if ok else "disabled")

    def toggle_pick(self):
        if self.picking:
            self._stop_pick()
        elif self._can_pick():
            self.picking = True
            self.map.set_draw_mode(True, "Devam noktası: rotanın üstüne tıkla")
            self.progress.configure(text="Haritada rotanın üstünde, teknenin devam edeceği yere tıkla", fg=AMBER)
        self._update_pick_btn()

    def _stop_pick(self):
        self.picking = False
        self.map.set_draw_mode(False)
        self._update_pick_btn()

    def _step_clicked(self, k):
        steps = (self.plan or {}).get("steps") or []
        if self.picking and 0 <= k < len(steps) and steps[k]["kind"] not in ("start", "transit", "end"):
            self.pick_resume(self.plan["segments"][steps[k]["seg"][0]][0])  # adimin basindan devam
        else:
            self.show_step(k)

    def _map_click(self, coords):
        if self.picking:
            self.pick_resume(coords)
        else:
            self.add_corner(coords)

    def pick_resume(self, coords):
        from survey_plan import nearest_on_route, step_index
        r = nearest_on_route(self.plan["segments"], (float(coords[0]), float(coords[1])))
        if r is None:
            return
        k, along, d, pt = r
        if d > self.PICK_MAX_M:
            self.progress.configure(text=f"Rotaya {d:.0f} m uzak tıkladın; çizginin üstüne tıkla", fg=AMBER)
            return
        self._resume = (k, round(along, 1), f"j{int(time.time() * 1000) % 10 ** 9}", pt)
        steps = self.plan.get("steps") or []
        s = step_index(steps, k + 1, "line")
        if s is not None:
            self.show_step(s, fit=False)
        self.map.highlight([pt, self.plan["segments"][k][1]], mark="buradan devam")
        what = f"Adım {s + 1}: {steps[s]['text']}" if s is not None else f"parça {k + 1}"
        self.progress.configure(text=f"Devam noktası seçildi · {what}\n"
                                     f"tekne önce oraya gider · Devam'a bas", fg=GREEN)
        self._stop_pick()
        set_button(self.run_btn, text="Buradan devam", kind="success", state="normal")

    def add_corner(self, coords):
        if not self.planning:
            return
        self.corners.append((float(coords[0]), float(coords[1])))
        self.map.draw_area(self.corners, editable=False, drawing=True)
        n = len(self.corners)
        self.info.configure(text=f"{n} köşe" + (" · bitirmek için çift tık / ilk köşe / Esc" if n >= 3 else ""),
                            fg=FG)

    def _on_map_edit(self, ev):
        t = ev.get("type")
        if t == "draw_done":
            if self.planning:
                self.toggle_planning()
            return
        if self.running or self.planning:  # gorev surerken plan kilitli: haritayi eski haline dondur
            self._redraw()
            return
        if t == "corner_move" and 0 <= ev["i"] < len(self.corners):
            self.corners[ev["i"]] = (ev["lat"], ev["lon"])
        elif t == "corner_insert" and 0 < ev["i"] <= len(self.corners):
            self.corners.insert(ev["i"], (ev["lat"], ev["lon"]))
        elif t == "corner_delete" and 0 <= ev["i"] < len(self.corners):
            if len(self.corners) <= 3:
                self.info.configure(text="⚠ Alan en az 3 köşe olmalı.", fg=AMBER)
                self._redraw()
                return
            del self.corners[ev["i"]]
        elif t == "lane_move" and self.plan and 0 <= ev["i"] < len(self.plan["lines"]):
            from survey_plan import finish_plan
            lines = list(self.plan["lines"])
            ln = list(lines[ev["i"]])
            ln[ev["end"]] = (ev["lat"], ev["lon"])
            lines[ev["i"]] = tuple(ln)
            # U donusleri ve dolanmalar tasinan uca gore yeniden
            over = self.plan.get("turn_overshoot_m", 0.0)
            self.plan = finish_plan(lines, self.plan["lanes"], self._obs_for_plan(), self.plan["bearing"],
                                    self.plan["area_m2"], self.plan.get("turn_radius", 0.0),
                                    self.plan.get("sample_m", self.sample or 1.0))
            self.plan["turn_overshoot_m"] = over
            self._edited = self._dirty = True
            self._render_tiles()
            lane = self.plan["lanes"][ev["i"]]
            self.info.configure(text=f"Hat {lane} {'başı' if ev['end'] == 0 else 'sonu'} taşındı. "
                                     "Ayar ya da köşe değişirse plan yeniden üretilir (elle değişiklik gider).",
                                fg=FG)
            self._redraw()
            return
        elif t == "obstacle_delete" and 0 <= ev["i"] < len(self.obstacles):
            del self.obstacles[ev["i"]]
            self._obstacles_changed(f"Engel {ev['i'] + 1} silindi.")
            return
        else:
            return
        self.regenerate()

    # --- plan uretimi ---
    def _params_changed(self, *_):
        if self._quiet or self.planning or self.running or len(self.corners) < 3:
            return
        if self._regen_job:
            self.after_cancel(self._regen_job)
        self._regen_job = self.after(400, self.regenerate)  # yazarken her tusa yeniden cizme

    def regenerate(self, fit=False):
        from survey_plan import plan_survey
        self._regen_job = None
        if len(self.corners) < 3 or self.running:
            return
        try:
            spacing = self._num("spacing", 0.5, 200)
            sample = self._num("sample", 0.2, 100)
            cruise = self._num("cruise", 10, 80) / 100.0
            b = self.vars["bearing"].get().strip().lower()
            bearing = None if b in ("", "oto", "otomatik", "auto") else float(b.replace(",", "."))
            turn = self._num("turn", 0, 50)
            plan = plan_survey(self.corners, spacing, bearing, obstacles=self._obs_for_plan(), turn_radius=turn,
                               sample_m=sample)
            if plan["line_count"] == 0:
                raise ValueError("alan bu hat aralığı için çok dar")
        except ValueError as e:
            self.info.configure(text=f"⚠ {e}", fg=AMBER)
            return
        lost = self._edited
        self.plan, self.sample, self.cruise = plan, sample, cruise
        self._show_turn_warning()
        self._edited, self._dirty = False, True
        set_button(self.run_btn, text="Başlat", kind="success", state="normal")
        self._render_tiles()
        self._redraw()
        if fit:
            self.map.fit(self.corners)
        msg = "Köşeleri / hat uçlarını sürükleyerek düzenleyebilirsin." if self.map.can_edit else "Plan hazır."
        kinds = [s["kind"] for s in plan.get("steps", [])]
        n_turn, n_det = kinds.count("turn"), kinds.count("detour")
        parts = ([f"{n_turn} U dönüşü"] if n_turn else []) + ([f"{n_det} engel dolanma"] if n_det else [])
        if parts:
            msg = f"{' · '.join(parts)} (ölçüm yok). " + msg
        if lost:
            msg = "Plan yeniden üretildi; elle taşınan hat uçları sıfırlandı. " + msg
        self.info.configure(text=msg, fg=AMBER if lost else FG)

    def _show_turn_warning(self):
        """bahr-gcs uyarisi: donus yaricapi hat araliginin yarisindan buyukse her donus alanin disina tasar."""
        over = (self.plan or {}).get("turn_overshoot_m") or 0.0
        if over > 0.5:
            self.turn_warn.configure(text=f"⚠ Dönüş yarıçapı hat aralığının yarısından büyük: her dönüş alanın "
                                          f"~{over:.0f} m dışına taşar. Yarıçapı küçült ya da hat aralığını aç.")
            self.turn_warn.pack(fill="x", pady=(0, 4), before=self._files_row)
        else:
            self.turn_warn.pack_forget()

    def make_plan(self):
        """Eski akisla uyum: cizim aciksa bitir, degilse yeniden uret."""
        if self.planning:
            self.toggle_planning()
        else:
            self.regenerate(fit=True)

    def _render_tiles(self):
        from survey_plan import sample_count
        p = self.plan
        if not p:
            for v in self.tiles.values():
                v.configure(text="—", fg=MUTED)
            return
        n = p["line_count"]
        lanes = p.get("lane_count") or n
        vals = {"area": f"{p['area_m2']:,.0f} m²".replace(",", " "), "length": f"{p['length_m']:,.0f} m".replace(",", " "),
                "time": f"~{self._eta_s(p['length_m'], n - 1) / 60:.0f} dk",
                "lines": str(lanes) + (f" ({n} parça)" if n != lanes else ""),
                "samples": f"~{sample_count(p['line_lengths'], self.sample or 1)}",
                "bearing": f"{p['bearing']:.0f}°" + ("" if self.vars["bearing"].get().strip().lower()
                                                      not in ("", "oto", "otomatik", "auto") else " oto")}
        for k, v in vals.items():
            self.tiles[k].configure(text=v, fg=AMBER if (k == "lines" and self._edited) else FG)

    def clear(self):
        if self.running:
            return
        if self.planning or self.picking:
            self.map.set_draw_mode(False)
        self.picking, self._resume = False, None
        self.planning, self.corners, self.plan, self.mission_id, self.loaded = False, [], None, None, False
        self._edited = self._dirty = False
        set_button(self.plan_btn, text="✏  Alanı çiz", kind="neutral")
        set_button(self.run_btn, text="Başlat", kind="neutral", state="disabled")
        self._redraw()
        self._render_tiles()
        self._idle_hint()
        self.progress.configure(text="")

    # --- kaydet / ac / liste ---
    def save_plan(self):
        from tkinter import filedialog
        if not self.plan:
            self.info.configure(text="⚠ Kaydedilecek plan yok.", fg=AMBER)
            return
        os.makedirs(PLANS_DIR, exist_ok=True)
        path = filedialog.asksaveasfilename(parent=self.winfo_toplevel(), initialdir=PLANS_DIR,
                                            initialfile=time.strftime("plan-%Y%m%d-%H%M.json"),
                                            defaultextension=".json", filetypes=[("BAHR plan", "*.json")])
        if not path:
            return
        data = dict(self.plan_data(), saved=time.strftime("%Y-%m-%d %H:%M:%S"))
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=1)
        self.info.configure(text=f"Plan kaydedildi: {os.path.basename(path)}", fg=GREEN)

    def plan_data(self):
        """Plan + engeller + ayarlar (dosyaya / calismaya kaydedilen bicim). Plan yoksa yalniz engeller+ayarlar."""
        d = {"bahr_plan": 1, "params": {k: v.get() for k, v in self.vars.items()},
             "obstacles": [[o[0], o[1], o[2], o[3], o[4]] for o in self.obstacles]}
        if self.plan:
            d.update(corners=[list(c) for c in self.corners],
                     lines=[[list(p), list(q)] for p, q in self.plan["lines"]], lanes=self.plan.get("lanes"),
                     edited=self._edited, area_m2=round(self.plan.get("area_m2") or 0.0, 1))
        return d

    def open_plan(self):
        from tkinter import filedialog
        if self.running:
            return
        path = filedialog.askopenfilename(parent=self.winfo_toplevel(), initialdir=PLANS_DIR if os.path.isdir(
            PLANS_DIR) else None, filetypes=[("BAHR plan", "*.json")])
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as f:
                d = json.load(f)
        except (OSError, ValueError) as e:
            self.info.configure(text=f"⚠ Plan açılamadı: {e}", fg=AMBER)
            return
        if self.load_plan_data(d, f"Plan açıldı: {os.path.basename(path)} ({d.get('saved', '')})"):
            self.on_plan_changed()  # calisma aciksa plani ona da yaz

    def load_plan_data(self, d, note=""):
        """plan_data() bicimini yukle (dosya ya da calisma). -> True: plan yuklendi."""
        from survey_plan import finish_plan, longest_edge_bearing, polygon_area_m2
        if not d.get("corners") and d.get("obstacles") is not None:  # plansiz calisma: yalniz engeller/ayarlar
            try:
                self.obstacles = [(float(o[0]), float(o[1]), float(o[2]), float(o[3]),
                                   str(o[4]) if len(o) > 4 else "") for o in d.get("obstacles") or []]
            except (ValueError, TypeError, IndexError):
                self.obstacles = []
            self._quiet = True
            for k, v in (d.get("params") or {}).items():
                if k in self.vars:
                    self.vars[k].set(str(v))
            self._quiet = False
            self._obstacles_changed(None)
            return False
        try:
            corners = [(float(a), float(b)) for a, b in d["corners"]]
            lines = [((float(p[0]), float(p[1])), (float(q[0]), float(q[1]))) for p, q in d["lines"]]
            if len(corners) < 3 or not lines:
                raise ValueError("boş plan")
            lanes = [int(x) for x in d["lanes"]] if d.get("lanes") and len(d["lanes"]) == len(lines) \
                else list(range(1, len(lines) + 1))
            obstacles = [(float(o[0]), float(o[1]), float(o[2]), float(o[3]), str(o[4]) if len(o) > 4 else "")
                         for o in d.get("obstacles") or []]
        except (ValueError, KeyError, TypeError) as e:
            self.info.configure(text=f"⚠ Plan açılamadı: {e}", fg=AMBER)
            return False
        if self.planning:
            self.map.set_draw_mode(False)
            self.planning = False
        self._quiet = True
        params = dict(d.get("params") or {})
        params.setdefault("turn", "0")  # U donusu oncesi kaydedilen planlar: yerinde donus (eski davranis)
        for k, v in params.items():
            if k in self.vars:
                self.vars[k].set(str(v))
        self._quiet = False
        self.corners = corners
        try:
            self.sample = self._num("sample", 0.2, 100)
            self.cruise = self._num("cruise", 10, 80) / 100.0
            turn = self._num("turn", 0, 50)
        except ValueError:
            self.sample, self.cruise, turn = 1.0, 0.3, 0.0
        b = self.vars["bearing"].get().strip().lower()
        bearing = longest_edge_bearing(corners) if b in ("", "oto", "otomatik", "auto") else float(b.replace(",", "."))
        self.obstacles = obstacles
        self.plan = finish_plan(lines, lanes, self._obs_for_plan(), bearing % 180, polygon_area_m2(corners),
                                turn, self.sample)
        self._obstacles_changed(None)  # haritada engelleri ciz (plan zaten hazir: yeniden uretme yok)
        self._edited, self._dirty, self.mission_id, self.loaded = bool(d.get("edited")), True, None, False
        set_button(self.plan_btn, text="✏  Yeniden çiz", kind="neutral")
        set_button(self.run_btn, text="Başlat", kind="success", state="normal")
        self._render_tiles()
        self._redraw()
        self.map.fit(corners)
        if note:
            self.info.configure(text=note, fg=GREEN)
        self.progress.configure(text="")
        return True

    def route_rows(self):
        """Rota listesi satirlari: (no, hat, nokta, enlem, boylam, ayak m, toplam m)."""
        from survey_plan import _dist_m
        rows, total, prev = [], 0.0, None
        for a, b, rec, lane in (self.plan.get("segments") or [] if self.plan else []):
            pts = ((a, "başı"), (b, "sonu")) if rec else ((b, "dolanma"),)  # dolanma: yalnizca ara noktalar
            for pt, kind in pts:
                if prev is not None and pt == prev:  # dolanmanin son noktasi = hattin basi
                    if kind == "başı" and rows:
                        rows[-1] = rows[-1][:2] + ("başı",) + rows[-1][3:]
                    continue
                leg = _dist_m(prev, pt) if prev else 0.0
                total += leg
                rows.append((len(rows) + 1, lane, kind, pt[0], pt[1], leg, total))
                prev = pt
        return rows

    def show_route_list(self):
        from tkinter import filedialog, ttk
        if not self.plan:
            self.info.configure(text="⚠ Önce bir plan oluştur.", fg=AMBER)
            return
        if self._route_win is not None and self._route_win.winfo_exists():
            self._route_win.destroy()
        w = self._route_win = tk.Toplevel(self)
        w.title("Rota listesi")
        w.configure(bg=BG)
        w.geometry("640x420")
        cols = (("no", "#", 40), ("line", "Hat", 50), ("kind", "Nokta", 60), ("lat", "Enlem", 120),
                ("lon", "Boylam", 120), ("leg", "Ayak m", 80), ("tot", "Toplam m", 90))
        tv = ttk.Treeview(w, columns=[c[0] for c in cols], show="headings", style="Bahr.Treeview")
        for key, cap, wd in cols:
            tv.heading(key, text=cap)
            tv.column(key, width=wd, anchor="e" if key not in ("kind",) else "w")
        rows = self.route_rows()
        for r in rows:
            tv.insert("", "end", values=(r[0], r[1], r[2], f"{r[3]:.7f}", f"{r[4]:.7f}", f"{r[5]:.1f}", f"{r[6]:.1f}"))
        bar = tk.Frame(w, bg=BG)
        bar.pack(fill="x", side="bottom", padx=10, pady=8)
        tk.Label(bar, text=f"{self.plan['line_count']} hat · {len(rows)} nokta · "
                           f"{self.plan['length_m']:.0f} m (hat başı → sonu, geçişler dahil)",
                 fg=MUTED, bg=BG, font=(FONT, 9)).pack(side="left")

        def export():
            path = filedialog.asksaveasfilename(parent=w, defaultextension=".csv", filetypes=[("CSV", "*.csv")],
                                                initialfile=time.strftime("rota-%Y%m%d-%H%M.csv"))
            if not path:
                return
            import csv
            with open(path, "w", newline="", encoding="utf-8") as f:
                wr = csv.writer(f)
                wr.writerow(["no", "hat", "nokta", "enlem", "boylam", "ayak_m", "toplam_m"])
                for r in rows:
                    wr.writerow([r[0], r[1], r[2], f"{r[3]:.8f}", f"{r[4]:.8f}", f"{r[5]:.2f}", f"{r[6]:.2f}"])

        button(bar, "CSV olarak kaydet", export, height=28, size=10).pack(side="right")
        tv.pack(fill="both", expand=True, padx=10, pady=(10, 0))

    # --- yurutme ---
    def toggle_run(self, reason=""):
        if not self.plan or self.planning:
            return
        starting = not self.running
        if starting and (self.mission_id is None or self._dirty):
            self.mission_id = time.strftime("gorev-%Y%m%d-%H%M%S")  # plan degisti: yeni gorev, hat 1'den
            self.loaded, self._dirty = False, False
            self._resume = None
            self.on_new_run(self.mission_id)
        if self.picking:
            self._stop_pick()
        self.running = starting
        set_button(self.run_btn, text="Duraklat" if self.running else "Devam",
                   kind="primary" if self.running else "success")
        if reason:
            self.progress.configure(text=reason, fg=AMBER)
        self._redraw()  # gorev surerken surukleme kapali

    def pause(self, reason):
        if self.running:
            self.toggle_run(reason)

    def cancel(self):
        self.pause("iptal edildi")
        self.mission_id_cancelled = self.mission_id
        self.clear()

    def request(self):
        """Komut paketindeki 'mission' alani. Gorev tanimi yalnizca Baslat'tan sonra, Pi onaylayana kadar."""
        if not (self.plan and self.mission_id):
            return None
        if self.running and not self.loaded and time.monotonic() - self._last_def_send > 0.5:
            self._last_def_send = time.monotonic()
            segs = self.plan["segments"]  # olcum hatlari + engel dolanma parcalari (rec False)
            self.link.send_raw({"type": "mission_def", "id": self.mission_id,
                                "lines": [[list(a), list(b)] for a, b, *_ in segs],
                                "rec": [bool(s[2]) for s in segs], "lane": [int(s[3]) for s in segs],
                                "sample_m": self.sample, "cruise": self.cruise})
        req = {"id": self.mission_id, "run": self.running and self.loaded}
        if self._resume and self.loaded:  # Pi onaylayana (from_id) kadar her pakette
            req["from"] = list(self._resume[:3])
        return req

    def obstacles_sync(self, st):
        """Engel listesi Pi'dekinden farkliysa saniyede bir gonder (Pi durumunda id doner)."""
        if not st:
            return
        pi = st.get("obstacles") or {}
        mine = self.obstacles_id()
        if pi.get("id") == mine or (not self.obstacles and not pi.get("n")):
            return
        if time.monotonic() - getattr(self, "_last_obs_send", 0.0) > 1.0:
            self._last_obs_send = time.monotonic()
            self.link.send_raw(self.obstacles_def())

    def update_status(self, m, armed):
        if not self.plan:
            self.state_lbl.configure(text="")
            return
        if not self.mission_id or (self._dirty and not self.running):
            self.state_lbl.configure(text="PLAN HAZIR", fg=MUTED)
            return
        self.loaded = bool(m and m.get("id") == self.mission_id)
        if self._resume and self.loaded and m.get("from_id") == self._resume[2]:
            self._resume = None  # Pi devam noktasini aldi
            if str(m.get("state", "")).startswith("devam noktası reddedildi"):
                self.progress.configure(text=m["state"], fg=RED)
        self._update_pick_btn()
        if not self.loaded:
            self.state_lbl.configure(text="Pi'ye yükleniyor…" if self.running else "PLAN HAZIR",
                                     fg=AMBER if self.running else MUTED)
            return
        state = m.get("state", "")
        if m.get("fault"):
            self.state_lbl.configure(text="DURDU", fg=RED)
            if not self._resume:
                self.progress.configure(text=f"⚠ {m['fault']}\nDevam ile kaldığı yerden sürer · "
                                             f"ya da ◎ Devam noktası seç ile başka yerden", fg=RED)
            if self.running:
                self.toggle_run()
            return
        if state == "tamamlandı" and not self._resume:
            self.state_lbl.configure(text="TAMAMLANDI", fg=GREEN)
            if self.running:
                self.toggle_run()
            self.progress.configure(text=f"{m.get('lines')} hatın hepsi tarandı", fg=GREEN)
            set_button(self.run_btn, text="Bitti", kind="neutral", state="disabled")
            return
        if self.running and not armed:
            self.progress.configure(text="Görev için önce ARM", fg=AMBER)
        g = m.get("guide")
        self.state_lbl.configure(text=f"{state.upper()}" if m.get("running") else "HAZIR",
                                 fg=GREEN if m.get("running") else MUTED)
        if g and m.get("line"):
            from survey_plan import remaining_on_segments
            segs = self.plan["segments"]
            idx = int(m["line"])  # Pi: parca no (1..), olcum hatti + dolanma parcalari
            rest = remaining_on_segments(segs, idx, m.get("kind", "line"), g["along"], g["len"])
            turns = sum(1 for s in segs[idx:] if s[2])
            eta = self._eta_s(rest, turns)
            lane, total = m.get("lane", idx), m.get("lane_total", len(segs))
            # o anki adim: listede ve haritada vurgula (adim degisince bir kez; haritayi kaydirmadan)
            from survey_plan import step_index
            steps = self.plan.get("steps") or []
            k = step_index(steps, idx, m.get("kind", "line"))
            if k is not None and k != self._cur_step:
                self.show_step(k, fit=False)
            now_txt = steps[k]["text"] if k is not None else f"hat {lane}/{total}"
            self.progress.configure(
                text=f"Adım {k + 1 if k is not None else '?'}/{len(steps)}: {now_txt}\n"
                     f"kalan {rest:.0f} m · ~{eta / 60:.0f} dk · sapma {g['left']:+.1f} m · gaz %{g['thr'] * 100:.0f}",
                fg=FG if m.get("running") else AMBER)
        elif m.get("block"):
            self.progress.configure(text=m["block"], fg=AMBER)


NTRIP_SETTINGS = os.path.join(os.environ.get("APPDATA") or os.path.expanduser("~"), "BAHR", "ntrip.json")
NTRIP_SAVED_KEYS = ("host", "port", "mount", "version")  # kullanici adi / sifre ASLA diske yazilmaz
NTRIP_DEFAULTS = {"host": "", "port": "2101", "mount": "", "version": "1"}


def load_ntrip_settings(path=NTRIP_SETTINGS):
    out = dict(NTRIP_DEFAULTS)
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        out.update({k: str(d[k]) for k in NTRIP_SAVED_KEYS if k in d})
    except (OSError, ValueError, TypeError):
        pass
    return out


def save_ntrip_settings(values, path=NTRIP_SETTINGS):
    """Yalnizca sunucu/port/mount point/surum kaydedilir (repo disinda, APPDATA/BAHR/ntrip.json)."""
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump({k: str(values.get(k, "")) for k in NTRIP_SAVED_KEYS}, f, indent=1)
    except OSError:
        pass


def rtk_chip(rtk):
    """Pi'nin 'rtk' durumu -> ust cubuktaki DUZELTME alani (yazi, renk). age: son yazilan RTCM'den beri sn."""
    if not rtk:
        return "—", MUTED
    age = rtk.get("age")
    if age is None:
        return "YOK", MUTED
    color = GREEN if age < 5 else AMBER if age < 30 else RED
    return (f"{age:.0f} s" if age < 100 else "ESKİ"), color


def _fmt_rate(bps):
    return f"{bps / 1024:.1f} kB/s" if bps >= 1024 else f"{bps:.0f} B/s"


class SettingsWindow:
    """Ayarlar penceresi (ust cubuktaki 'Ayarlar'): solda menu, sagda secilen bolum (Surus, RTK / NTRIP).
    Kapatinca yok edilmez, gizlenir: NTRIP baglantisi ve surus kontrolleri pencere kapaliyken de calisir."""

    MENU_W, PAGE_W = 118, 340
    WIDTH = MENU_W + PAGE_W + 36

    def __init__(self, root):
        self.root = root
        w = self.win = tk.Toplevel(root)
        w.withdraw()
        w.title("BAHR-GCS · Ayarlar")
        w.configure(bg=BG)
        w.resizable(False, False)
        w.transient(root)
        w.protocol("WM_DELETE_WINDOW", self.hide)
        w.bind("<Escape>", lambda e: self.hide())
        body = tk.Frame(w, bg=BG)
        body.pack(fill="both", expand=True, padx=12, pady=12)
        self.menu = tk.Frame(body, bg=BG, width=self.MENU_W)
        self.menu.pack(side="left", fill="y", padx=(0, 12))
        self.menu.pack_propagate(False)
        self.content = tk.Frame(body, bg=BG, width=self.PAGE_W)
        self.content.pack(side="left", fill="both", expand=True)
        self.pages, self.menu_btns, self.current = {}, {}, None
        self.visible = False

    def add_page(self, title):
        """Yeni bolum -> (kart, baslik satiri). Ilk eklenen acik gelir."""
        c, head = card(self.content, title)
        self.pages[title] = c
        b = button(self.menu, title, lambda t=title: self.select(t), height=34, size=11)
        b.pack(fill="x", pady=(0, 6))
        self.menu_btns[title] = b
        if self.current is None:
            self.select(title)
        return c, head

    def select(self, title):
        for t, c in self.pages.items():
            if t != title:
                c.pack_forget()
        self.pages[title].pack(fill="x")
        for t, b in self.menu_btns.items():
            set_button(b, kind="primary" if t == title else "neutral")
        self.current = title
        if self.visible:  # bolumler farkli boyda: pencereyi yeni bolume gore boyutla (yer ayni)
            self.win.update_idletasks()
            self.win.geometry(f"{self.WIDTH}x{self.win.winfo_reqheight()}")

    def toggle(self):
        self.hide() if self.visible else self.show()

    def show(self, page=None):
        if page:
            self.select(page)
        w, r = self.win, self.root
        w.update_idletasks()
        # haritanin degil sag sutunun (kamera) ustune: harita ayri (WebView) penceresi, ustune binmesin
        x = r.winfo_rootx() + r.winfo_width() - self.WIDTH - 16
        y = r.winfo_rooty() + 90
        w.geometry(f"{self.WIDTH}x{w.winfo_reqheight()}+{max(0, x)}+{max(0, y)}")
        if sys.platform == "win32" and not getattr(self, "_dark", False):
            self._dark = True
            try:  # koyu Windows baslik cubugu (DWMWA_USE_IMMERSIVE_DARK_MODE = 20)
                import ctypes
                hwnd = ctypes.windll.user32.GetParent(w.winfo_id())
                v = ctypes.c_int(1)
                ctypes.windll.dwmapi.DwmSetWindowAttribute(hwnd, 20, ctypes.byref(v), ctypes.sizeof(v))
            except (OSError, AttributeError):
                pass
        w.deiconify()
        w.lift()
        w.focus_force()
        self.visible = True

    def hide(self):
        self.win.withdraw()
        self.visible = False


class NtripPanel(tk.Frame):
    """RTK / NTRIP: caster'a baglanir, RTCM'yi Pi'ye (UDP 5006) iletir; caster ve Pi tarafini gosterir.
    Kullanici adi / sifre yalnizca bu pencerenin belleginde durur."""

    def __init__(self, master, head, pi_host):
        super().__init__(master, bg=CARD)
        self.pi_host = pi_host
        self.client = self.forwarder = None
        self.sum_lbl = tk.Label(head, text="kapalı", fg=MUTED, bg=CARD, font=(FONT, 9, "bold"))
        self.sum_lbl.pack(side="right")
        saved = load_ntrip_settings()
        form = tk.Frame(self, bg=CARD)
        form.pack(fill="x")
        form.columnconfigure(1, weight=1)
        self.vars = {}
        entry = dict(height=26, fg_color=CARD2, border_color=BORDER, text_color=FG, font=(FONT, 11))
        rows = (("host", "Sunucu", saved["host"], ""), ("port", "Port", saved["port"], ""),
                ("mount", "Mount point", saved["mount"], ""), ("user", "Kullanıcı", "", ""),
                ("password", "Şifre", "", "•"))
        for i, (key, label, val, show) in enumerate(rows):
            tk.Label(form, text=label, fg=MUTED, bg=CARD, font=(FONT, 9)).grid(row=i, column=0, sticky="w",
                                                                           padx=(0, 8), pady=(0, 3))
            v = tk.StringVar(value=val)
            e = ctk.CTkEntry(form, textvariable=v, show=show, **entry)
            e.grid(row=i, column=1, sticky="ew", pady=(0, 3))
            self.vars[key] = v
        self.ver_var = tk.StringVar(value="NTRIP v2" if saved["version"] == "2" else "NTRIP v1")
        ctk.CTkSegmentedButton(form, values=["NTRIP v1", "NTRIP v2"], variable=self.ver_var, height=24,
                               font=(FONT, 10), selected_color=BLUE, unselected_color=CARD2,
                               fg_color=CARD2).grid(row=len(rows), column=1, sticky="w", pady=(2, 4))
        btns = tk.Frame(self, bg=CARD)
        btns.pack(fill="x", pady=(4, 4))
        btns.columnconfigure((0, 1), weight=1, uniform="n")
        self.conn_btn = button(btns, "Bağlan", self.connect, kind="primary", height=30, size=11)
        self.conn_btn.grid(row=0, column=0, sticky="ew", padx=(0, 4))
        self.disc_btn = button(btns, "Kes", self.disconnect, height=30, size=11)
        set_button(self.disc_btn, state="disabled")
        self.disc_btn.grid(row=0, column=1, sticky="ew", padx=(4, 0))
        self.info = tk.Label(self, text="Caster bilgilerini girip Bağlan'a bas.", fg=MUTED, bg=CARD,
                             font=(MONO, 9), anchor="w", justify="left", wraplength=300)
        self.info.pack(fill="x", pady=(2, 8))
        self._last = None

    @property
    def active(self):
        return self.client is not None

    def connect(self):
        host, mount = self.vars["host"].get().strip(), self.vars["mount"].get().strip()
        try:
            port = int(self.vars["port"].get().strip())
            if not 0 < port < 65536:
                raise ValueError
        except ValueError:
            self.info.configure(text="Geçersiz port", fg=RED)
            return
        if not host or not mount:
            self.info.configure(text="Sunucu ve mount point gerekli", fg=RED)
            return
        version = 2 if self.ver_var.get().endswith("2") else 1
        save_ntrip_settings({"host": host, "port": port, "mount": mount, "version": version})
        from ntrip_client import NtripClient, RtcmForwarder
        self.forwarder = RtcmForwarder(self.pi_host)
        self.client = NtripClient(host, port, mount, self.vars["user"].get(), self.vars["password"].get(),
                                  self.forwarder.send, version=version)
        self.client.start()
        self._last = None
        set_button(self.conn_btn, kind="neutral", state="disabled")
        set_button(self.disc_btn, state="normal")

    def disconnect(self):
        if self.client:
            self.client.stop()
            self.forwarder.close()
        self.client = self.forwarder = None
        self._last = None
        set_button(self.conn_btn, kind="primary", state="normal")
        set_button(self.disc_btn, state="disabled")

    def close(self):
        self.disconnect()

    def update_ntrip(self, st):
        """Her tick: teknenin konumunu GGA icin istemciye ver, caster + Pi durumunu goster."""
        pos = (((st or {}).get("gnss") or {}).get("pos")) or {}
        rtk = (st or {}).get("rtk")
        c = self.client
        if c and pos.get("type", "NONE") != "NONE":
            c.set_position(pos.get("lat"), pos.get("lon"), pos.get("hgt"), pos.get("sats_used"))
        lines = []
        if c:
            s = c.stats()
            age = "—" if s["age"] is None else f"{s['age']:.1f} s önce"
            state = s["state"] + (f": {s['error']}" if s["error"] and s["state"] != "bağlı" else "")
            lines.append(f"Caster: {state}")
            lines.append(f"  {_fmt_rate(s['bps'])} · {s['frames']} çerçeve · son {age}")
            if s["types"]:
                lines.append("  tipler: " + " ".join(str(t) for t in sorted(k for k in s["types"] if k)))
            lines.append("  GGA: " + ("tekne konumu gönderiliyor" if s["gga"] else
                                      "konum bekleniyor (VRS GGA olmadan veri yollamaz)"))
            ok = s["state"] == "bağlı" and s["age"] is not None and s["age"] < 5
            summary = (f"bağlı · {_fmt_rate(s['bps'])}" if ok else s["state"],
                       GREEN if ok else AMBER if s["state"] in ("bağlanıyor", "bağlı") else RED)
        else:
            summary = ("kapalı", MUTED)
        if rtk:
            pa = "—" if rtk.get("age") is None else f"{rtk['age']:.1f} s önce"
            lines.append(f"Pi → GNSS: {rtk['frames']} çerçeve · {_fmt_rate(rtk.get('bps', 0))} · son {pa}")
            if rtk.get("bad") or rtk.get("dropped") or rtk.get("werr"):
                lines.append(f"  bozuk paket {rtk.get('bad', 0)} · yazılamayan {rtk.get('dropped', 0)}")
        elif st:
            lines.append("Pi → GNSS: Pi RTCM bilgisi yollamıyor (eski boat_control?)")
        if pos.get("diff_age"):
            lines.append(f"Alıcı: düzeltme yaşı {pos['diff_age']:.1f} s · {pos.get('type')}")
        text = "\n".join(lines) if lines else "Caster bilgilerini girip Bağlan'a bas."
        look = (text, summary)
        if look != self._last:
            self._last = look
            self.info.configure(text=text, fg=MUTED)
            self.sum_lbl.configure(text=summary[0], fg=summary[1])


class Readings(tk.Frame):
    """Haritanin altinda acilir kapanir anlik olcum tablosu; olcumleri PC'ye de CSV olarak yazar."""

    COLS = (("n", "#", 50), ("saat", "Saat (UTC)", 90), ("lat", "Enlem", 110), ("lon", "Boylam", 110),
            ("depth", "Derinlik m", 90), ("corr", "Düzeltilmiş m", 100), ("fix", "Fix", 90), ("line", "Hat", 50))

    def __init__(self, master, folder):
        from tkinter import ttk
        super().__init__(master, bg=CARD)
        self.folder = folder
        bar = self.bar = tk.Frame(self, bg=CARD)
        bar.pack(fill="x")
        self.folder_for = None  # App: gorev id -> klasor (calismanin seferi ise calismanin runs/ klasoru)
        self.toggle_btn = button(bar, "Ölçümler (0)  ▾", self.toggle, height=26, size=10)
        self.toggle_btn.pack(side="left")
        self.summary = tk.Label(bar, text="", fg=MUTED, bg=CARD, font=(FONT, 9))
        self.summary.pack(side="left", padx=10)
        st = ttk.Style()
        st.theme_use("clam")
        st.configure("Bahr.Treeview", background=CARD2, fieldbackground=CARD2, foreground=FG, rowheight=22,
                     borderwidth=0, font=(MONO, 9))
        st.configure("Bahr.Treeview.Heading", background=CARD, foreground=MUTED, relief="flat", font=(FONT, 9, "bold"))
        st.map("Bahr.Treeview", background=[("selected", "#1f3b63")])
        self.table = ttk.Treeview(self, columns=[c[0] for c in self.COLS], show="headings", height=7,
                                  style="Bahr.Treeview")
        for key, title, w in self.COLS:
            self.table.heading(key, text=title)
            self.table.column(key, width=w, anchor="e" if key not in ("saat", "fix") else "center")
        self.open = False
        self.points = []
        self.last_n = 0
        self.mission_id = None
        self._csv = None

    def toggle(self):
        self.open = not self.open
        if self.open:
            self.table.pack(fill="x", pady=(6, 0))
        else:
            self.table.pack_forget()
        self._label()

    def _label(self):
        self.toggle_btn.configure(text=f"Ölçümler ({len(self.points)})  {'▴' if self.open else '▾'}")

    def ingest(self, survey):
        """Pi'nin son 5 olcumunden yenilerini al. -> yeni noktalar listesi."""
        if not survey or not survey.get("id"):
            return []
        if survey["id"] != self.mission_id:
            self.mission_id, self.points = survey["id"], []
            self.table.delete(*self.table.get_children())
            # arayuz yeniden acilinca Pi son 5 olcumu yine yollar: CSV'de olanlar tekrar yazilmasin
            self.last_n = self._open_csv(survey["id"])
        new = [p for p in survey.get("recent", []) if p["n"] > self.last_n]
        missed = new[0]["n"] - self.last_n - 1 if new else 0
        for p in new:
            self.points.append(p)
            t = time.strftime("%H:%M:%S", time.gmtime(p["gnss_unix"])) if p.get("gnss_unix") else "—"
            fmt = lambda v, n=2: "—" if v is None else f"{v:.{n}f}"  # noqa: E731
            self.table.insert("", 0, values=(p["n"], t, f"{p['lat']:.7f}", f"{p['lon']:.7f}", fmt(p["depth_m"]),
                                             fmt(p["depth_corr_m"]), p.get("fix") or "—", p.get("line")))
            if self._csv:
                self._csv_w.writerow([p.get(k) for k in self._fields])
            self.last_n = p["n"]
        if self._csv and new:
            self._csv.flush()
        if len(self.table.get_children()) > 500:
            for iid in self.table.get_children()[500:]:
                self.table.delete(iid)
        depths = [p["depth_m"] for p in self.points if p.get("depth_m") is not None]
        if depths:
            self.summary.configure(
                text=f"Pi'de {survey['count']} ölçüm · derinlik {min(depths):.2f}–{max(depths):.2f} m"
                     + (f" · derinliksiz atlanan {survey['no_depth']}" if survey.get("no_depth") else "")
                     + (f" · {missed} ölçüm ekranda kaçtı (Pi'de kayıtlı)" if missed > 0 else ""))
        self._label()
        return new

    def _open_csv(self, mission_id):
        import csv
        import os
        if self._csv:
            self._csv.close()
        folder = self.folder_for(mission_id) if self.folder_for else self.folder
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"{mission_id}.csv")
        new = not os.path.exists(path)
        last_n = 0
        if not new:  # -> dosyadaki son olcum no
            try:
                with open(path, encoding="utf-8") as f:
                    for row in csv.reader(f):
                        if row and row[0].isdigit():
                            last_n = max(last_n, int(row[0]))
            except OSError:
                pass
        self._csv = open(path, "a", newline="", encoding="utf-8")
        self._csv_w = csv.writer(self._csv)
        self._fields = ("n", "gnss_unix", "lat", "lon", "fix", "sats", "depth_m", "depth_corr_m", "roll", "pitch",
                        "heading", "line")
        if new:
            self._csv_w.writerow(self._fields)
        return last_n


TOPBG = "#10151c"  # ust cubuk zemini


class CompassTape(tk.Canvas):
    """Ust cubuktaki yatay pusula seridi: ortadaki isaret burun yonu."""

    W, H, PPD = 170, 46, 2.4  # piksel / derece

    def __init__(self, master):
        super().__init__(master, width=self.W, height=self.H, bg=TOPBG, highlightthickness=0)
        self._last = "init"
        self.set(None)

    def set(self, hdg):
        key = None if hdg is None else round(hdg * 2) / 2
        if key == self._last:
            return
        self._last = key
        self.delete("all")
        cx = self.W / 2
        if key is not None:
            half = cx / self.PPD
            for d in range(int(math.floor((key - half) / 5) * 5), int(key + half) + 6, 5):
                x = cx + (d - key) * self.PPD
                if not 4 <= x <= self.W - 4:
                    continue
                dd = d % 360
                major = dd % 15 == 0
                self.create_line(x, 33, x, 33 - (7 if major else 4), fill="#5b6675" if major else "#2c3644")
                if major and 12 <= x <= self.W - 12:  # kenarda yarim kalan etiketi yazma
                    card_ = {0: "N", 90: "E", 180: "S", 270: "W"}.get(dd)
                    # kenara yaklastikca soluklasan etiketler
                    fade = abs(x - cx) > cx * 0.6
                    self.create_text(x, 11, text=card_ or f"{dd:03d}", font=(FONT, 9 if card_ else 8, "bold"),
                                     fill=(FG if card_ else MUTED) if not fade else "#4a5462")
        self.create_line(cx, 18, cx, 35, fill=BLUE if key is not None else "#3a4556", width=2)
        self.create_polygon(cx - 5, 44, cx + 5, 44, cx, 37, fill=BLUE if key is not None else "#3a4556")


ASSETS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets")  # tools/make_logo_assets.py uretir


def load_asset(name, height=None, width=None):
    """pc/assets/<name> (PIL RGBA, istenirse olcekli) ya da None: varlik / Pillow yoksa eski cizime dusulur."""
    try:
        from PIL import Image
        im = Image.open(os.path.join(ASSETS, name)).convert("RGBA")
    except Exception:  # noqa: BLE001
        return None
    if height or width:
        k = (height / im.height) if height else (width / im.width)
        im = im.resize((max(1, round(im.width * k)), max(1, round(im.height * k))), Image.LANCZOS)
    return im


def to_photo(im):
    from PIL import ImageTk
    return ImageTk.PhotoImage(im)


def logo_widget(parent, bg, size=46, name="icon.png"):
    """Uygulama logosu (assets) ya da yoksa eski cizim."""
    im = load_asset(name, height=size)
    if im is None:
        c = tk.Canvas(parent, width=46, height=46, bg=bg, highlightthickness=0)
        TopBar._draw_logo(c)
        return c
    lbl = tk.Label(parent, bg=bg, bd=0, highlightthickness=0)
    lbl.image = to_photo(im)  # referans: yoksa cop toplayici resmi siler
    lbl.configure(image=lbl.image)
    return lbl


def set_app_icon(root):
    """Pencere + gorev cubugu + sonraki tum pencerelerin simgesi. CTk kendi simgesini ~200 ms sonra koyar: sonra
    tekrar uygulanir."""
    ico = os.path.join(ASSETS, "icon.ico")
    if sys.platform != "win32" or not os.path.exists(ico):
        return

    def apply():
        try:
            root.iconbitmap(ico)
            root.iconbitmap(default=ico)
        except tk.TclError:
            pass
    apply()
    root.after(350, apply)


class TopBar(tk.Frame):
    """BAHR-GCS ust cubugu: baglanti, pusula, telemetri, mod, Arm/Disarm/RTL."""

    def __init__(self, master, on_arm, on_disarm, on_rtl, on_settings=None, on_home=None):
        super().__init__(master, bg=TOPBG)
        inner = tk.Frame(self, bg=TOPBG)
        inner.pack(fill="x", padx=18, pady=10)
        tk.Frame(self, bg=BORDER, height=1).pack(fill="x", side="bottom")

        # logo + ad (logoya / ada tikla: acilis ekrani, calismalar)
        logo = logo_widget(inner, TOPBG, 46)
        logo.pack(side="left")
        names = tk.Frame(inner, bg=TOPBG)
        names.pack(side="left", padx=(12, 0))
        title = tk.Label(names, text="BAHR-GCS", fg=FG, bg=TOPBG, font=(FONT, 15, "bold"))
        title.pack(anchor="w")
        self.subtitle = tk.Label(names, text="HYDROGRAPHIC RECONNAISSANCE", fg=MUTED, bg=TOPBG,
                                 font=(FONT, 8, "bold"))
        self.subtitle.pack(anchor="w")
        if on_home:
            for w in (logo, names, title, self.subtitle):
                w.configure(cursor="hand2")
                w.bind("<Button-1>", lambda e: on_home())
        self._sep(inner)

        # baglanti
        self.dot = tk.Canvas(inner, width=14, height=14, bg=TOPBG, highlightthickness=0)
        self.dot.pack(side="left", padx=(0, 10))
        self.conn = ctk.CTkLabel(inner, text="", corner_radius=4, height=30, width=140, font=(FONT, 12, "bold"))
        self.conn.pack(side="left")
        self.linkp = ctk.CTkLabel(inner, text="", corner_radius=4, height=30, width=84, font=(FONT, 12, "bold"))
        self.linkp.pack(side="left", padx=(8, 0))
        self._sep(inner)

        self.compass = CompassTape(inner)
        self.compass.pack(side="left")
        self._sep(inner)

        # sag taraf: butonlar, mod kutusu
        btn = dict(height=36, corner_radius=6, border_width=1, font=(FONT, 12, "bold"))
        if on_settings:
            ctk.CTkButton(inner, text="⚙  Ayarlar", command=on_settings, width=96, fg_color=TOPBG,
                          hover_color=CARD2, border_color="#5b6675", text_color=FG, **btn).pack(side="right",
                                                                                               padx=(8, 0))
        self.rtl_btn = ctk.CTkButton(inner, text="RTL", command=on_rtl, width=58, fg_color=TOPBG,
                                     hover_color=CARD2, border_color="#5b6675", text_color=FG, **btn)
        self.rtl_btn.pack(side="right")
        ctk.CTkButton(inner, text="Disarm", command=on_disarm, width=74, fg_color="#3a1619", hover_color="#5a1d22",
                      border_color=RED, text_color="#ff7b72", **btn).pack(side="right", padx=(0, 8))
        self.arm_btn = ctk.CTkButton(inner, text="Arm", command=on_arm, width=104, fg_color=TOPBG,
                                     hover_color=CARD2, border_color=BORDER, text_color=MUTED, **btn)
        self.arm_btn.pack(side="right", padx=(0, 8))
        self._arm_look = None
        modebox = tk.Frame(inner, bg=TOPBG)
        modebox.pack(side="right", padx=(0, 18))
        self.mode_lbl = ctk.CTkLabel(modebox, text="", fg_color=CARD2, corner_radius=4, width=110, height=26,
                                     font=(FONT, 12, "bold"), text_color=MUTED)
        self.mode_lbl.pack(pady=(0, 4))
        self.arm_lbl = ctk.CTkLabel(modebox, text="", fg_color=CARD2, corner_radius=4, width=110, height=26,
                                    font=(FONT, 12, "bold"), text_color=MUTED)
        self.arm_lbl.pack()

        # telemetri alanlari
        fields = tk.Frame(inner, bg=TOPBG)
        fields.pack(side="left", fill="x", expand=True)
        self.f = {}
        for key, label, unit in (("speed", "SPEED", "m/s"), ("heading", "HEADING", "deg"), ("depth", "DEPTH", "m"),
                                 ("temp", "WATER TEMP", "°C"), ("battery", "BATTERY", "%"), ("sats", "UYDU", ""),
                                 ("gps", "GPS", ""), ("rtk", "DÜZELTME", "")):
            self.f[key] = self._field(fields, label, unit)
        self._cache = {}
        self._speed, self._last_fix = None, None

    def set_project(self, name):
        """Alt baslikta acik calisma (tikla: calismalar)."""
        self.subtitle.configure(text=f"⌂ ÇALIŞMA · {name.upper()}" if name else "⌂ ÇALIŞMASIZ",
                                fg="#79c0ff" if name else MUTED)

    @staticmethod
    def _draw_logo(c):
        # yuvarlak koseli beyaz kare: dort kose dairesi + iki dikdortgen
        c.create_oval(1, 1, 13, 13, fill="#ffffff", outline="")
        c.create_oval(33, 1, 45, 13, fill="#ffffff", outline="")
        c.create_oval(1, 33, 13, 45, fill="#ffffff", outline="")
        c.create_oval(33, 33, 45, 45, fill="#ffffff", outline="")
        c.create_rectangle(7, 1, 39, 45, fill="#ffffff", outline="")
        c.create_rectangle(1, 7, 45, 39, fill="#ffffff", outline="")
        c.create_oval(9, 9, 37, 37, outline="#1f6feb", width=2)
        for i in range(8):  # pusula gulu
            a = math.radians(i * 45)
            r = 13 if i % 2 == 0 else 8
            c.create_line(23, 23, 23 + r * math.sin(a), 23 - r * math.cos(a), fill="#1f6feb", width=2 if i % 2 == 0
                          else 1)
        c.create_polygon(23, 12, 27, 26, 23, 23, 19, 26, fill="#58a6ff", outline="#1f6feb")

    @staticmethod
    def _sep(parent):
        tk.Frame(parent, bg=BORDER, width=1, height=40).pack(side="left", padx=16)

    def _field(self, parent, label, unit):
        f = tk.Frame(parent, bg=TOPBG)
        f.pack(side="left", fill="x", expand=True, padx=(0, 8))
        tk.Label(f, text=label, fg=MUTED, bg=TOPBG, font=(FONT, 8, "bold")).pack(anchor="w")
        row = tk.Frame(f, bg=TOPBG)
        row.pack(anchor="w")
        v = tk.Label(row, text="—", fg=FG, bg=TOPBG, font=(FONT, 15, "bold"))
        v.pack(side="left")
        if unit:
            tk.Label(row, text=unit, fg=MUTED, bg=TOPBG, font=(FONT, 9)).pack(side="left", anchor="s", padx=(4, 0),
                                                                             pady=(0, 3))
        return v

    def _set(self, key, text, color=FG):
        if self._cache.get(key) != (text, color):
            self._cache[key] = (text, color)
            if key in self.f:
                self.f[key].configure(text=text, fg=color)

    def _pill(self, w, key, text, fg, bg):
        if self._cache.get(key) != (text, fg, bg):
            self._cache[key] = (text, fg, bg)
            w.configure(text=text, text_color=fg, fg_color=bg)

    def set_arm(self, text, fg, border, bg=TOPBG):
        look = (text, fg, border, bg)
        if look != self._arm_look:
            self.arm_btn.configure(text=text, text_color=fg, border_color=border, fg_color=bg)
            self._arm_look = look

    def set_rtl(self, enabled, active):
        look = (enabled, active)
        if self._cache.get("rtl") == look:
            return
        self._cache["rtl"] = look
        if active:
            self.rtl_btn.configure(state="normal", fg_color="#0d2a4d", border_color=BLUE, text_color="#79c0ff")
        elif enabled:
            self.rtl_btn.configure(state="normal", fg_color=TOPBG, border_color="#5b6675", text_color=FG)
        else:  # ev noktasi yok
            self.rtl_btn.configure(state="disabled", fg_color=TOPBG, border_color=BORDER, text_color="#4a5462")

    def _speed_from(self, p):
        """GNSS konum farkindan yer hizi (m/s), yumusatilmis."""
        t = p.get("gps_unix")
        if t is None:
            return self._speed
        if self._last_fix and t > self._last_fix[0]:
            t0, lat0, lon0 = self._last_fix
            dt = t - t0
            if dt > 3:
                self._speed = None
            else:
                k = math.cos(math.radians(lat0))
                dn = math.radians(p["lat"] - lat0) * 6371000.0
                de = math.radians(p["lon"] - lon0) * 6371000.0 * k
                v = math.hypot(dn, de) / dt
                self._speed = v if self._speed is None else self._speed + 0.3 * (v - self._speed)
        if not self._last_fix or t > self._last_fix[0]:
            self._last_fix = (t, p["lat"], p["lon"])
        return self._speed

    def update(self, st, link_hz, mode):
        """st: Pi durumu ya da None. link_hz: son 1 sn'de gelen durum paketi. mode: (yazi, renk)."""
        if st:
            self.dot.delete("all")
            self.dot.create_oval(2, 2, 12, 12, fill=GREEN, outline="")
            self._pill(self.conn, "conn", "CONNECTED", GREEN, "#12301b")
            col, bg = (GREEN, "#12301b") if link_hz >= 6 else (AMBER, "#3a2a0a") if link_hz >= 2 else (RED, "#3a1619")
            self._pill(self.linkp, "link", f"LINK {link_hz:.0f} Hz", col, bg)
        else:
            self.dot.delete("all")
            self.dot.create_oval(2, 2, 12, 12, fill="#3a4556", outline="")
            self._pill(self.conn, "conn", "DISCONNECTED", "#ff7b72", "#3a1619")
            self._pill(self.linkp, "link", "LINK —", AMBER, "#3a2a0a")
        self._pill(self.mode_lbl, "mode", mode[0], mode[1], CARD2)
        armed = bool(st and st.get("armed"))
        self._pill(self.arm_lbl, "armlbl", "ARMED" if armed else "DISARMED", GREEN if armed else FG,
                   "#12301b" if armed else CARD2)

        hd = (st or {}).get("heading")
        g = (st or {}).get("gnss") or {}
        h = g.get("hdg") or {}
        self.compass.set(hd["deg"] if hd else None)
        if hd:
            # fuzyon hatasi (std) varsa ona, yoksa GNSS'in kendi hdg_std'sine bak
            err = hd.get("std") if hd.get("std") is not None else (h.get("hdg_std") or 9)
            good = hd["src"] == "gnss" and err < 1
            self._set("heading", f"{hd['deg']:.0f}",
                      GREEN if good else AMBER if hd["src"] in ("imu", "ins") else FG)
        else:
            self._set("heading", "—", MUTED)

        p = g.get("pos") or {}
        if p and p.get("type", "NONE") != "NONE":
            v = self._speed_from(p)
            self._set("speed", "—" if v is None else f"{v:.2f}", FG if v is not None else MUTED)
        else:
            self._set("speed", "—", MUTED)
        if p:
            label, color = FIX_NAMES.get(p.get("type"), (p.get("type") or "—", AMBER))
            self._set("gps", label, color)
            self._set("sats", str(p.get("sats_used", "—")), FG)
        elif g and not g.get("link"):
            self._set("gps", "VERİ YOK", RED)
            self._set("sats", "—", MUTED)
        else:
            self._set("gps", "—", MUTED)
            self._set("sats", "—", MUTED)

        self._set("rtk", *rtk_chip((st or {}).get("rtk")))

        d = (st or {}).get("depth") or {}
        self._set("depth", f"{d['depth']:.2f}" if d.get("depth") is not None else "—",
                  FG if d.get("depth") is not None else MUTED)
        self._set("temp", f"{d['temp']:.1f}" if d.get("temp") is not None else "—",
                  FG if d.get("temp") is not None else MUTED)
        bat = (st or {}).get("battery") or {}  # batarya sensoru takilinca Pi "battery": {"pct": ..} gonderir
        self._set("battery", f"{bat['pct']:.0f}" if bat.get("pct") is not None else "—",
                  FG if bat.get("pct") is not None else MUTED)


RIGHT_W = 540                    # sag sutun (kamera + gorevler); sol sutun kaldirildi
VIDEO_SIZE = (508, 286)          # kamera 16:9, sag sutun genisliginde

TASK_NONE, TASK_GOTO, TASK_SURVEY = "Görev seç", "Buraya git", "Alan taraması"


class App:
    def __init__(self, root, link, map_backend="tk", log_dir=None, project=None):
        # oturum kaydi (log_dir None ise kapali: testler proje klasorune yazmasin)
        self.log = None
        self._log_rx = 0.0
        self._log_mission_id = None
        if log_dir:
            from session_log import SessionLog
            try:
                self.log = SessionLog(log_dir, {"host": link.addr[0], "port": link.addr[1], "map": map_backend})
                link.on_packet = lambda st: self.log.status(st, self._log_ctx)
            except OSError as e:
                print(f"[kayit] acilamadi: {e}", file=sys.stderr)
        self._log_ctx = {}  # son gonderilen komut + surus modu (her tick guncellenir)
        self.root, self.link = root, link
        self.armed = False
        self.hw, self._hw_scan = None, 0
        root.title("BAHR Kontrol")
        root.configure(fg_color=BG)
        try:
            root.after(0, lambda: root.state("zoomed"))  # Windows: tam ekran (gorev cubugu gorunur)
        except tk.TclError:
            root.attributes("-zoomed", True)
        root.bind("<F11>", lambda e: root.attributes("-fullscreen", not root.attributes("-fullscreen")))

        # --- ust cubuk: baglanti, pusula, telemetri, mod, Arm/Disarm/RTL (Bosluk tusu da DISARM) ---
        root.title("BAHR-GCS")
        self.topbar = TopBar(root, self.toggle_arm, self.disarm, self.rtl, lambda: self.settings.toggle(),
                             self.go_home)
        self.go_home_requested = False
        self.topbar.pack(fill="x")
        self._pi_armed = False
        self.channel_win = None
        self.home = None          # ev noktasi (lat, lon): haritada sag tik -> "Ev noktası yap"
        self.rtl_on = False       # RTL istendi: ev noktasina Buraya git ile gidiliyor

        # sol: harita (kalan alani kaplar) · sag: kamera, altinda gorevler (sol sutun 2026-12-07'de kaldirildi;
        # surus ve RTK Ayarlar penceresinde, IMU haritanin kosesinde)
        body = tk.Frame(root, bg=BG)
        body.pack(fill="both", expand=True, padx=20, pady=(14, 20))
        # sag sutun sabit genislikte: uzun bir durum metni haritayi sikistirmasin
        right = tk.Frame(body, bg=BG, width=RIGHT_W)
        right.pack(side="right", fill="y")
        right.pack_propagate(False)
        center = tk.Frame(body, bg=BG)
        center.pack(side="left", fill="both", expand=True, padx=(0, 16))
        self.right_col, self.center_col = right, center

        c, head = card(center, "Harita")
        c.pack(fill="both", expand=True)
        self.readings = Readings(c, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "surveys"))
        self.readings.pack(side="bottom", fill="x", padx=16, pady=(0, 12))
        self.map_panel = MapPanel(c, head, backend=map_backend)
        # Leaflet haritasi klavye odagini alirsa da Bosluk = DISARM, H = yon tutma
        self.map_panel.on_key = self._map_key
        self.map_panel.on_home = self.set_home
        self.map_panel.pack(fill="both", expand=True, padx=16, pady=(0, 6))

        c, head = card(right, "Kamera")
        c.pack(fill="x", pady=(0, 12))
        self.video_panel = VideoPanel(c, VideoReceiver(link.addr[0], size=VIDEO_SIZE), head)
        self.video_panel.pack(padx=16, pady=(0, 14))
        self.cam_card = c
        # IMU: haritanin sag alt kosesinde kucuk 3B tekne (MapPanel.update_imu); derinlik karti kaldirildi
        # (anlik derinlik ust cubukta DEPTH, olcumler haritada renkli noktalar)

        # --- ayarlar penceresi (ust cubuk 'Ayarlar'): Surus + RTK/NTRIP; solda menu ---
        self.settings = SettingsWindow(root)
        # Pi uyarisi (or. "once DISARM, sonra tekrar ARM") surus bolumu kapaliyken de ana ekranda gorunsun
        self.warn_lbl = tk.Label(right, text="", fg=AMBER, bg=BG, font=(FONT, 10, "bold"), anchor="w",
                                 justify="left", wraplength=RIGHT_W - 20, cursor="hand2")
        self.warn_lbl.bind("<Button-1>", lambda e: self.settings.show("Sürüş"))

        # --- surus: Ayarlar penceresinde ---
        c, head = self.settings.add_page("Sürüş")
        # baslik sagi: Pi uyarisi varsa o, yoksa joystick durumu
        self.drive_sum = tk.Label(head, text="", fg=MUTED, bg=CARD, font=(FONT, 9))
        self.drive_sum.pack(side="right")
        c = tk.Frame(c, bg=CARD)
        c.pack(fill="x", padx=2, pady=(4, 0))
        self.joy = Joystick(c, size=210)
        self.joy.pack(padx=16, pady=(0, 8))
        self.hh = False
        hh_row = tk.Frame(c, bg=CARD)
        hh_row.pack(fill="x", padx=16, pady=(10, 0))
        self.hh_switch = ctk.CTkSwitch(hh_row, text="Yön tutma  (H)", command=self._hh_switched,
                                       font=(FONT, 12, "bold"), text_color=FG, progress_color=BLUE,
                                       button_color="#ffffff", fg_color="#30363d")
        self.hh_switch.pack(side="left")
        tk.Label(hh_row, text="Boşluk = DISARM", fg=MUTED, bg=CARD, font=(FONT, 8)).pack(side="right")
        self.hh_lbl = tk.Label(c, text="", fg=MUTED, bg=CARD, font=(MONO, 9), anchor="w", justify="left")
        self.hh_lbl.pack(fill="x", padx=16, pady=(2, 4))
        bars = tk.Frame(c, bg=CARD)
        bars.pack(fill="x", padx=16)
        self.bar_l, self.lbl_l = self._bar_row(bars, "Sol", 0)
        self.bar_r, self.lbl_r = self._bar_row(bars, "Sağ", 1)
        self.info = tk.Label(c, text="", fg=MUTED, bg=CARD, font=(FONT, 9), anchor="w", justify="left",
                             wraplength=300)
        self.info.pack(fill="x", padx=16, pady=(2, 4))
        joy_row = tk.Frame(c, bg=CARD)
        joy_row.pack(fill="x", padx=16, pady=(4, 12))
        self.joy_lbl = tk.Label(joy_row, text="", fg=MUTED, bg=CARD, font=(FONT, 9), anchor="w")
        self.joy_lbl.pack(side="left")
        button(joy_row, "Joystick kanalları", self.open_channels, height=26, size=10).pack(side="right")
        self._joy_text = ("", MUTED)

        # --- gorevler: acilir menuden secilen gorevin kontrolleri acilir, digerleri gizli ---
        c, head = card(right, "Görevler")
        c.pack(fill="x", pady=(0, 12))
        self.task_card = c
        self.task_var = tk.StringVar(value=TASK_NONE)
        self.task_menu = ctk.CTkOptionMenu(head, values=[TASK_NONE, TASK_GOTO, TASK_SURVEY], variable=self.task_var,
                                           command=self._task_selected, width=150, height=28, fg_color=CARD2,
                                           button_color=CARD2, button_hover_color=BORDER, dropdown_fg_color=CARD2,
                                           dropdown_hover_color=BORDER, text_color=FG, font=(FONT, 11, "bold"),
                                           dropdown_font=(FONT, 11))
        self.task_menu.pack(side="right")
        tk.Frame(c, bg=CARD, height=10).pack(fill="x", padx=16)  # secim yokken alt bosluk (kenarligi ortmesin)
        # kameranin altinda yer sinirli (alan taramasi ~930 px istiyor): secilen gorev kaydirilabilir alanda,
        # kart sutunun altina kadar uzar
        self.task_body = ctk.CTkScrollableFrame(c, fg_color=CARD, corner_radius=0, scrollbar_button_color=BORDER,
                                                scrollbar_button_hover_color="#3a4556")
        tb = self.task_body
        self.task_note = tk.Label(tb, text="", fg=AMBER, bg=CARD, font=(FONT, 9), anchor="w", justify="left",
                                  wraplength=RIGHT_W - 80)
        self.task_frames = {TASK_GOTO: tk.Frame(tb, bg=CARD), TASK_SURVEY: tk.Frame(tb, bg=CARD)}
        self.map_panel.build_goto_controls(self.task_frames[TASK_GOTO])
        # gorev durumu (or. "Pi'ye yukleniyor") baslikta menuyle cakismasin: alan taramasi bolumunun ustunde
        survey_head = tk.Frame(self.task_frames[TASK_SURVEY], bg=CARD)
        survey_head.pack(fill="x", pady=(0, 6))
        tk.Label(survey_head, text="Durum", fg=MUTED, bg=CARD, font=(FONT, 9)).pack(side="left")
        self.mission = MissionPanel(self.task_frames[TASK_SURVEY], survey_head, self.map_panel, link)
        self.mission.pack(fill="x")
        self.map_panel.on_goto_selected = lambda: self._select_task(TASK_GOTO)
        self._task = TASK_NONE

        # --- RTK / NTRIP: Ayarlar penceresinde ---
        c, head = self.settings.add_page("RTK · NTRIP")
        self.ntrip = NtripPanel(c, head, link.addr[0])
        self.ntrip.info.configure(wraplength=SettingsWindow.PAGE_W - 40)
        self.ntrip.pack(fill="x", padx=16, pady=(0, 6))

        # oturum kaydinin yeri (sag sutunun altinda)
        if self.log:
            rel = os.path.relpath(self.log.dir, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
            self.log_lbl = tk.Label(right, text=f"● Oturum kaydı: {rel}", fg=MUTED, bg=BG, font=(FONT, 8),
                                    anchor="w", justify="left", wraplength=RIGHT_W - 20)
        else:
            self.log_lbl = tk.Label(right, text="Oturum kaydı kapalı", fg=MUTED, bg=BG, font=(FONT, 8), anchor="w")
        self.log_lbl.pack(side="bottom", fill="x", padx=4, before=self.cam_card)

        # kisayollar yalnizca bir yazi kutusuna yazilmiyorken: 2026-12-04 hata — NTRIP/plan kutularina bosluk
        # yazinca tekne DISARM oluyor, "h" yazinca yon tutma aciliyordu
        root.bind("<space>", lambda e: None if self._typing(e) else self.disarm("Boşluk"))
        root.bind("<h>", lambda e: None if self._typing(e) else self.toggle_hh())
        root.bind("<H>", lambda e: None if self._typing(e) else self.toggle_hh())
        for key, fn in (("<space>", lambda: self.disarm("Boşluk")), ("<h>", self.toggle_hh), ("<H>", self.toggle_hh)):
            # Ayarlar penceresi odaktayken de (Surus orada): Bosluk = DISARM
            self.settings.win.bind(key, lambda e, f=fn: None if self._typing(e) else f())
        root.protocol("WM_DELETE_WINDOW", self.quit)
        # --- calisma (acilis ekranindan): plan otomatik kaydedilir, her Baslat yeni olcum seferi ---
        self.project, self._proj_job, self._view_run, self._runs_refresh_t = project, None, None, 0.0
        self.topbar.set_project(project.name if project else "")
        if project:
            self._open_project(project)
        self._link_drop_shown = False
        link.start_sender()  # Pi'ye 20 Hz gonderim ayri is parcaciginda (Tk donsa da baglanti kopmasin)
        self.tick()

    @staticmethod
    def _typing(event):
        """Olay bir yazi kutusundan mi geldi (kisayol degil, yazilan harf)."""
        try:
            return event.widget.winfo_class() in ("Entry", "TEntry", "Text", "Spinbox", "TSpinbox", "TCombobox")
        except (AttributeError, tk.TclError):
            return False

    def _map_key(self, k):
        """Leaflet haritasi klavye odagindayken basilan tuslar."""
        if k == "space":
            self.disarm("Boşluk (harita)")
        elif k == "h":
            self.toggle_hh()
        elif k == "esc" and self.mission.planning:
            self.mission.toggle_planning()  # cizimi bitir

    def _task_busy(self):
        """Calisan gorev varsa adi (o surerken baska goreve gecilmez)."""
        if self.map_panel.nav_on:
            return TASK_GOTO
        if self.mission.running:
            return TASK_SURVEY
        return None

    def _task_selected(self, choice):
        busy = self._task_busy()
        if busy and choice != busy:
            self.task_var.set(self._task)  # secimi geri al
            self.task_note.configure(text=f"“{busy}” sürüyor · başka göreve geçmek için önce durdur")
            self.task_note.pack(fill="x", padx=16, pady=(0, 8), before=self.task_frames[busy])
            self.root.after(3000, self.task_note.pack_forget)
            return
        self._select_task(choice)

    def _select_task(self, choice):
        busy = self._task_busy()
        if busy and choice != busy:
            return
        if self.mission.planning and choice != TASK_SURVEY:
            self.mission.toggle_planning()  # kose secimi acik kalmasin
        for name, frame in self.task_frames.items():
            if name == choice:
                frame.pack(fill="x", padx=(10, 4), pady=(0, 12))
            else:
                frame.pack_forget()
        if choice in self.task_frames:  # gorev secili: kart sutunun altina kadar, icerik kaydirilabilir
            self.task_card.pack_configure(fill="both", expand=True)
            self.task_body.pack(fill="both", expand=True, padx=(6, 4), pady=(0, 8))
            self.task_body._parent_canvas.yview_moveto(0)
        else:
            self.task_body.pack_forget()
            self.task_card.pack_configure(fill="x", expand=False)
        self.task_var.set(choice)
        self._task = choice


    def _show_arm(self):
        """ARM dugmesi: yerel istek + Pi'nin gercek durumu."""
        if not self.armed:
            if getattr(self, "_link_dropped", False):  # Pi baglanti kopmasiyla DISARM etti: tek tikla yeniden
                self.topbar.set_arm("Arm (koptu)", AMBER, AMBER, "#3a2a0a")
            else:
                self.topbar.set_arm("Arm", MUTED, BORDER)
        elif self._pi_armed:
            self.topbar.set_arm("Armed", "#ffffff", GREEN, "#238636")
        else:
            self.topbar.set_arm("Arm bekliyor", AMBER, AMBER, "#3a2a0a")  # Pi henuz kabul etmedi

    # --- ev noktasi / RTL ---
    def set_home(self, coords):
        self.home = (float(coords[0]), float(coords[1]))
        self.map_panel.set_home(self.home)

    def rtl(self):
        """Eve don: gorevi duraklat, ev noktasina 'Buraya git' ile git."""
        if not self.home:
            return
        if self.mission.running:
            self.mission.pause("RTL ile duraklatıldı · Devam ile kaldığı yerden sürer")
        self.map_panel.set_goto(self.home)  # Gorevler menusunu "Buraya git"e cevirir
        self.map_panel.start_nav()
        self.rtl_on = True
        if not self.armed:
            self.map_panel.nav_lbl.configure(text="RTL için önce Arm", fg=AMBER)

    def _drive_mode(self, st):
        """Ust cubuktaki mod kutusu: Pi durumundan surus modu."""
        if not st:
            return "UNKNOWN", MUTED
        if (st.get("mission") or {}).get("running"):
            return "TARAMA", BLUE
        if (st.get("nav") or {}).get("active"):
            return ("RTL", "#79c0ff") if self.rtl_on else ("GİT", BLUE)
        if (st.get("hh") or {}).get("state") == "acik":
            return "YÖN TUT", GREEN
        return "MANUEL", FG

    def _set_drive_sum(self, text, color):
        if (text, color) != getattr(self, "_drive_sum_last", None):
            self.drive_sum.configure(text=text, fg=color)
            self._drive_sum_last = (text, color)
            if text.startswith("⚠"):  # ana ekranda da (tikla: Surus bolumu)
                self.warn_lbl.configure(text=text)
                self.warn_lbl.pack(fill="x", padx=4, pady=(0, 10), before=self.task_card)
            else:
                self.warn_lbl.pack_forget()

    def toggle_hh(self):
        self.hh_switch.toggle()  # anahtarin komutu _hh_switched'i cagirir

    def _hh_switched(self):
        self.hh = bool(self.hh_switch.get())

    def _show_hh(self, hh):
        """Pi'nin yon tutma durumunu goster (acik/kapali/bekliyor/imu yok/hata)."""
        state = (hh or {}).get("state", "kapali")
        if state == "acik":
            tgt = hh.get("target")
            tgt_txt = f"hedef {tgt:+.1f}° · fark {((tgt - hh['heading'] + 180) % 360 - 180):+.1f}°" \
                if tgt is not None else "dönüyor"
            self.hh_lbl.configure(text=f"yön tutma açık · {tgt_txt}\n"
                                       f"dönüş hızı {hh['rate']:+.1f}°/s (istenen {hh['rate_des']:+.1f})", fg=GREEN)
        elif state == "hata":
            self.hh_lbl.configure(text=f"⚠ YÖN TUTMA DURDU: {hh.get('fault', '')}\n"
                                       "kapatıp açarak sıfırla", fg=RED)
        elif state == "imu yok":
            self.hh_lbl.configure(text="⚠ IMU verisi yok, normal sürüşe dönüldü", fg=AMBER)
        elif state == "bekliyor":
            self.hh_lbl.configure(text="yön tutma ARM bekliyor", fg=MUTED)
        else:
            self.hh_lbl.configure(text="", fg=MUTED)

    def _bar_row(self, parent, name, row):
        tk.Label(parent, text=name, fg=MUTED, bg=CARD, font=(FONT, 10, "bold"), width=4, anchor="w").grid(
            row=row, column=0)
        bar = Bar(parent, width=180, height=14)
        bar.grid(row=row, column=1, pady=4, padx=6)
        lbl = tk.Label(parent, text="—", fg=FG, bg=CARD, font=(MONO, 10), width=8, anchor="e")
        lbl.grid(row=row, column=2)
        return bar, lbl

    def toggle_arm(self):
        self.disarm("Arm düğmesi") if self.armed else self._set_arm(True)

    def disarm(self, why="Disarm düğmesi"):
        if self.log:
            self.log.event("gui", "disarm", {"neden": why, "armli_miydi": self.armed})
        self._set_arm(False)
        self.joy.center()
        if hasattr(self, "map_panel") and self.map_panel.nav_on:
            self.map_panel.stop_nav("DISARM ile durduruldu")
        if hasattr(self, "mission"):
            self.mission.pause("DISARM ile duraklatıldı · Devam ile kaldığı yerden sürer")

    def _set_arm(self, on):
        self.armed = on
        if on:
            self._link_dropped = False
        self._show_arm()

    def open_channels(self):
        if self.channel_win is not None and self.channel_win.winfo_exists():
            self.channel_win.lift()
            return
        self.channel_win = ChannelWindow(self.root)

    def _poll_hw(self):
        """Fiziksel joystick'i oku; yoksa 2 sn'de bir ara. Cikarilirsa DISARM."""
        if self.hw is None:
            self._hw_scan -= 1
            if self._hw_scan <= 0:
                self._hw_scan = SEND_HZ * 2
                self.hw = HwJoystick.find()
            if self.hw is None:
                self._set_joy("Joystick yok · fare", MUTED)
                return
        ctl = self.hw.read_controls()
        if ctl is None:
            self.hw = None
            self.disarm("joystick çıkarıldı")
            self._set_joy("Joystick çıkarıldı → DISARM", RED)
            return
        throttle, turn, mode = ctl
        self.joy.set_pos(turn, throttle)
        side = "sağ" if turn > 0 else "sol" if turn < 0 else "düz"
        way = "geri" if throttle < 0 else "ileri"
        self._set_joy(f"Joystick · {mode} · {way} %{round(abs(throttle) * 100)} · {side} "
                      f"%{round(abs(turn) * 100)}", GREEN if throttle or turn else FG)

    def _set_joy(self, text, color):
        if (text, color) != self._joy_text:
            self._joy_text = (text, color)
            self.joy_lbl.configure(text=text, fg=color)

    def tick(self):
        self.link.poll()
        self._poll_hw()
        mp, ms = self.map_panel, self.mission
        touched = abs(self.joy.x) > 0.05 or abs(self.joy.y) > 0.05
        if mp.nav_on and touched:
            mp.stop_nav("joystick ile elle sürüşe geçildi")  # elle mudahale otomatigi iptal eder
        if ms.running and touched:
            ms.pause("joystick ile duraklatıldı · Devam ile kaldığı yerden sürer")
        if ms.running and mp.nav_on:
            mp.stop_nav("görev başladı")
        # komutu birak; gonderici is parcacigi saniyede 20 kez yollar (Tk takilsa da)
        self.link.set_command(self.armed, self.joy.y, self.joy.x, self.hh, mp.nav_request(), ms.request())
        st = self.link.status if self.link.alive() else None
        if self.armed and st and not st["armed"] and st.get("note") == "once DISARM, sonra tekrar ARM":
            # Pi baglanti kopmasi (>0.5 s komut yok) yuzunden DISARM etti ve yeniden ARM icin once DISARM
            # bekliyor. Eskiden arayuz ARMED/"Arm bekliyor" kalip tekne sessizce duruyordu.
            self._link_dropped = True
            self.disarm("bağlantı koptu: Pi güvenlik için DISARM etti")
        mp.update_nav(st.get("nav") if st else None, armed=bool(st and st["armed"]))
        ms.update_status(st.get("mission") if st else None, armed=bool(st and st["armed"]))
        ms.obstacles_sync(st)  # engel listesi Pi'ye (Pi bolgeye girilirse otonom gidisi durdurur)
        survey = st.get("survey") if st else None
        live = self._view_run is None  # calismada eski bir sefer gosteriliyorsa canli noktalar haritaya cizilmez
        if survey and survey.get("id") != self.readings.mission_id and live:
            mp.clear_soundings()
        new = self.readings.ingest(survey)
        if new and live:
            mp.add_soundings(new)
        if new and self.project and time.monotonic() - self._runs_refresh_t > 5.0:
            self._refresh_runs()
        self._show_hh(st.get("hh") if st else None)
        if not mp.nav_on:
            self.rtl_on = False  # vardi, DUR'a basildi ya da baska hedef secildi
        self._pi_armed = bool(st and st["armed"])
        self._show_arm()
        self.topbar.update(st, self.link.rate(), self._drive_mode(st))
        self.topbar.set_rtl(enabled=self.home is not None, active=self.rtl_on)
        if st:
            self.bar_l.set(st["left_us"])
            self.bar_r.set(st["right_us"])
            self.lbl_l.configure(text=f"{st['left_us']} µs")
            self.lbl_r.configure(text=f"{st['right_us']} µs")
            state = "ARMED" if st["armed"] else "DISARMED"
            text = f"Pi: {state} · mod: {st['mode']} · güç sınırı: %{round(st['limit'] * 100)}"
            if st.get("note"):
                text += f"\n⚠ {st['note']}"
            self.info.configure(text=text, fg=AMBER if st.get("note") else MUTED)
            # kart kapaliyken de Pi uyarisi (or. "joystick'i ortala") basliktan gorunsun
            if st.get("note"):
                self._set_drive_sum(f"⚠ {st['note']}", AMBER)
            else:
                self._set_drive_sum(self._joy_text[0].replace("Joystick · ", ""), self._joy_text[1])
        else:
            self._set_drive_sum(self._joy_text[0].replace("Joystick · ", ""), self._joy_text[1])
            for bar, lbl in ((self.bar_l, self.lbl_l), (self.bar_r, self.lbl_r)):
                bar.set(None)
                lbl.configure(text="—")
            self.info.configure(text="Pi'den yanıt gelmiyor. boat_control.py çalışıyor mu?", fg=MUTED)
        self.map_panel.update_imu(st.get("imu") if st else None, linked=bool(st))
        self.video_panel.update_video()
        self.ntrip.update_ntrip(st)
        self.map_panel.update_map(st.get("gnss") if st else None, st.get("heading") if st else None)
        if self.log:
            try:
                self._log_tick(st)
            except Exception as e:  # kayit hatasi kontrol dongusunu asla durdurmasin
                self.log.ok, self.log.error = False, f"{type(e).__name__}: {e}"
                self.log_lbl.configure(text=f"⚠ Oturum kaydı durdu: {self.log.error}", fg=AMBER)
        self.root.after(1000 // SEND_HZ, self.tick)

    def _log_tick(self, st):
        lg, mp, ms = self.log, self.map_panel, self.mission
        # telemetri satirlarini Link.poll her paket icin yazar; burada yalnizca baglami guncelle
        self._log_ctx = {"link_hz": self.link.rate(), "cmd_arm": self.armed, "cmd_thr": self.joy.y,
                         "cmd_yaw": self.joy.x, "cmd_hh": self.hh, "drive_mode": self._drive_mode(st)[0]}
        lg.watch_pi(st)
        r6 = (lambda p: None if p is None else (round(p[0], 7), round(p[1], 7)))
        lg.watch_gui({"arm_istegi": self.armed, "yon_tutma": self.hh, "gorev_secimi": self._task,
                      "hedef": r6(mp.goto), "git": mp.nav_on, "rtl": self.rtl_on, "ev": r6(self.home),
                      "kose_secimi": ms.planning, "tarama_calisiyor": ms.running,
                      "engeller": [(round(o[0], 7), round(o[1], 7), o[2], o[3]) for o in ms.obstacles],
                      "joystick": "bagli" if self.hw is not None else "yok",
                      "leaflet": getattr(mp.view, "ready", None)})
        if ms.mission_id != self._log_mission_id:  # yeni plan: ayrintilari bir kez yaz
            self._log_mission_id = ms.mission_id
            if ms.plan and ms.mission_id:
                lg.event("gui", "gorev_plani", {
                    "id": ms.mission_id, "koseler": ms.corners, "hat_sayisi": ms.plan.get("line_count"),
                    "yol_m": round(ms.plan.get("length_m", 0), 1), "alan_m2": round(ms.plan.get("area_m2", 0), 1),
                    "hat_yonu": ms.plan.get("bearing"), "hat_araligi": ms.vars["spacing"].get(),
                    "olcum_araligi_m": ms.sample, "seyir_gazi": ms.cruise})
        if self.log_lbl and not lg.ok and lg.error:
            self.log_lbl.configure(text=f"⚠ Oturum kaydı durdu: {lg.error}", fg=AMBER)
            lg.error = ""
        lg.tick()

    # --- calisma ---
    LIVE_RUN = "Canlı ölçüm (bu oturum)"

    def _open_project(self, p):
        from projects import OLD_SURVEYS_DIR
        self.root.title(f"BAHR-GCS · {p.name}")
        ms = self.mission
        self.readings.folder_for = lambda mid: p.runs_dir if any(r["id"] == mid for r in p.data["runs"]) \
            else OLD_SURVEYS_DIR
        self.task_var.set(TASK_SURVEY)
        self._task_selected(TASK_SURVEY)
        if p.plan:
            ms.load_plan_data(p.plan, f"Çalışma açıldı: {p.name} · plan hazır, Başlat ile yeni ölçüm seferi")
        else:
            ms.info.configure(text=f"Yeni çalışma: {p.name} · “Alanı çiz” ile planı yap (tekne bağlı olmasa da olur)",
                              fg=FG)
        ms.on_plan_changed = self._plan_changed
        ms.on_new_run = self._new_run
        bar = self.readings.bar
        self.run_var = tk.StringVar(value=self.LIVE_RUN)
        self.run_menu = ctk.CTkOptionMenu(bar, values=[self.LIVE_RUN], variable=self.run_var,
                                          command=self._run_selected, width=260, height=26, fg_color=CARD2,
                                          button_color=CARD2, button_hover_color=BORDER, dropdown_fg_color=CARD2,
                                          dropdown_hover_color=BORDER, text_color=FG, font=(FONT, 10),
                                          dropdown_font=(FONT, 10))
        self.run_menu.pack(side="right")
        tk.Label(bar, text="Sefer", fg=MUTED, bg=CARD, font=(FONT, 9)).pack(side="right", padx=(0, 6))
        button(bar, "＋ Eski ölçüm ekle", self._import_run, height=26, size=10).pack(side="right", padx=(0, 12))
        self._refresh_runs()

    def _plan_changed(self):
        if self._proj_job:
            self.root.after_cancel(self._proj_job)
        self._proj_job = self.root.after(1000, self._save_project)

    def _save_project(self):
        self._proj_job = None
        if not self.project:
            return
        try:
            self.project.set_plan(self.mission.plan_data())
        except OSError as e:
            self.mission.info.configure(text=f"⚠ Çalışma kaydedilemedi: {e}", fg=AMBER)

    def _new_run(self, run_id):
        """Baslat ile yeni gorev: calismaya yeni olcum seferi; harita canli olcumlere doner."""
        self._save_project()
        self.project.add_run(run_id)
        self._refresh_runs()
        if self.run_var.get() != self.LIVE_RUN:
            self.run_var.set(self.LIVE_RUN)
            self._run_selected(self.LIVE_RUN)

    def _refresh_runs(self):
        self._runs_refresh_t = time.monotonic()
        items = {self.LIVE_RUN: None}
        for i, r in enumerate(self.project.runs(), 1):
            s = r["started"]
            items[f"Sefer {i} · {s[8:10]}.{s[5:7]}.{s[:4]} {s[11:16]} · {r['count']} ölçüm"] = r
        cur = self.run_var.get()
        cur_id = (self._run_items.get(cur) or {}).get("id") if getattr(self, "_run_items", None) else None
        self._run_items = items
        self.run_menu.configure(values=list(items))
        if cur_id:  # sayac degisince etiket degisir: ayni seferi secili tut
            self.run_var.set(next((k for k, v in items.items() if v and v["id"] == cur_id), self.LIVE_RUN))

    def _run_selected(self, label):
        from projects import read_points
        r = self._run_items.get(label)
        mp = self.map_panel
        mp.clear_soundings()
        if r is None:
            self._view_run = None
            mp.add_soundings(self.readings.points)
            return
        self._view_run = r["id"]
        pts = read_points(r["csv"])
        mp.add_soundings(pts)
        if pts:
            mp.fit([(p["lat"], p["lon"]) for p in pts])
        n = sum(1 for p in pts if p.get("depth_m") is not None)
        self.mission.info.configure(text=f"Haritada {label.split(' · ')[0]}: {n} ölçüm "
                                         f"(yeni sefer için Başlat; canlıya dönmek için Sefer menüsü)", fg=FG)

    def _import_run(self):
        from tkinter import filedialog

        from projects import OLD_SURVEYS_DIR
        paths = filedialog.askopenfilenames(parent=self.root, title="Eski ölçüm CSV'si ekle",
                                            initialdir=OLD_SURVEYS_DIR if os.path.isdir(OLD_SURVEYS_DIR) else None,
                                            filetypes=[("Ölçüm CSV", "*.csv")])
        added = []
        for path in paths:
            try:
                added.append(self.project.import_csv(path))
            except OSError as e:
                self.mission.info.configure(text=f"⚠ Eklenemedi: {os.path.basename(path)}: {e}", fg=AMBER)
        if added:
            self._refresh_runs()
            last = next(k for k, v in self._run_items.items() if v and v["id"] == added[-1])
            self.run_var.set(last)
            self._run_selected(last)

    def go_home(self):
        """Acilis ekranina (calismalar) don. Tekne ARM'liyken ya da gorev surerken olmaz."""
        if self.armed or self._pi_armed or self.mission.running or self.map_panel.nav_on:
            import tkinter.messagebox as mb
            mb.showwarning("BAHR-GCS", "Çalışmalara dönmek için önce görevi / GİT'i durdur ve DISARM et.",
                           parent=self.root)
            return
        if self._proj_job:
            self.root.after_cancel(self._proj_job)
            self._save_project()
        self.go_home_requested = True
        self.quit()

    def quit(self):
        self.armed = False
        self.link.stop_sender()
        for _ in range(3):  # Pi'ye disarm komutu yolla
            self.link.send(False, 0.0, 0.0)
        if self.log:
            self.log.close()
        self.ntrip.close()
        self.map_panel.close()
        self.root.destroy()


HOSTS = (("Kablo / radyo", "10.43.0.1"), ("Ev Wi-Fi", "192.168.3.14"))


class StartScreen(tk.Frame):
    """Acilis ekrani: calismalar (ac / yeni), calismasiz devam, baglanti (Pi adresi + yanit veriyor mu).
    on_open(project ya da None, host) ile ana ekrana gecilir."""

    def __init__(self, root, host, port, on_open, projects_dir=None):
        from projects import PROJECTS_DIR
        super().__init__(root, bg=BG)
        self.root, self.port, self.on_open = root, port, on_open
        self.projects_dir = projects_dir or PROJECTS_DIR
        self.probe, self._probe_host, self._job = None, None, None
        root.title("BAHR-GCS")
        root.configure(fg_color=BG)

        wrap = tk.Frame(self, bg=BG)
        wrap.place(relx=0.5, rely=0.0, anchor="n", relwidth=0.86, relheight=1.0)
        head = tk.Frame(wrap, bg=BG)
        head.pack(fill="x", pady=(40, 26))
        if load_asset("wordmark_full.png") is not None:
            # buyuk yazi logosu (BAHR + konturlar + GCS), yaninda ikon ve alt baslik
            logo_widget(head, BG, 120, "wordmark_full.png").pack(side="left")
            names = tk.Frame(head, bg=BG)
            names.pack(side="left", padx=(22, 0), pady=(10, 0))
            tk.Frame(names, bg=BORDER, width=1, height=64).pack(side="left", padx=(0, 22))
            tk.Label(names, text="HYDROGRAPHIC\nRECONNAISSANCE", fg=FG, bg=BG, justify="left",
                     font=(FONT, 11, "bold")).pack(anchor="w")
            tk.Label(names, text="otonom batimetri · yer kontrol istasyonu", fg=MUTED, bg=BG,
                     font=(FONT, 10)).pack(anchor="w")
        else:
            logo = logo_widget(head, BG, 46)
            logo.pack(side="left")
            names = tk.Frame(head, bg=BG)
            names.pack(side="left", padx=(14, 0))
            tk.Label(names, text="BAHR-GCS", fg=FG, bg=BG, font=(FONT, 22, "bold")).pack(anchor="w")
            tk.Label(names, text="HYDROGRAPHIC RECONNAISSANCE · otonom batimetri", fg=MUTED, bg=BG,
                     font=(FONT, 10, "bold")).pack(anchor="w")

        cols = tk.Frame(wrap, bg=BG)
        cols.pack(fill="both", expand=True, pady=(0, 30))
        side = tk.Frame(cols, bg=BG, width=380)
        side.pack(side="right", fill="y", padx=(20, 0))
        side.pack_propagate(False)

        # --- calismalar ---
        c, h = card(cols, "Çalışmalar")
        c.pack(side="left", fill="both", expand=True)
        self.count_lbl = tk.Label(h, text="", fg=MUTED, bg=CARD, font=(FONT, 9))
        self.count_lbl.pack(side="right")
        self.list_box = ctk.CTkScrollableFrame(c, fg_color=CARD, corner_radius=0, scrollbar_button_color=BORDER)
        self.list_box.pack(fill="both", expand=True, padx=10, pady=(0, 12))

        # --- yeni calisma ---
        c, h = card(side, "Yeni çalışma")
        c.pack(fill="x", pady=(0, 14))
        body = tk.Frame(c, bg=CARD)
        body.pack(fill="x", padx=16, pady=(0, 14))
        tk.Label(body, text="Ad (ör. Gölet 1, Havuz kuzey)", fg=MUTED, bg=CARD, font=(FONT, 9)).pack(anchor="w")
        self.name_var = tk.StringVar()
        e = ctk.CTkEntry(body, textvariable=self.name_var, height=32, fg_color=CARD2, border_color=BORDER,
                         text_color=FG, font=(FONT, 12))
        e.pack(fill="x", pady=(4, 8))
        e.bind("<Return>", lambda ev: self.create())
        button(body, "＋  Oluştur ve planla", self.create, kind="primary", height=34, size=12).pack(fill="x")
        self.new_msg = tk.Label(body, text="Tekne bağlı olmasa da alanı çizip planı önceden yapabilirsin.",
                                fg=MUTED, bg=CARD, font=(FONT, 9), wraplength=330, justify="left", anchor="w")
        self.new_msg.pack(fill="x", pady=(8, 0))

        # --- baglanti ---
        c, h = card(side, "Bağlantı")
        c.pack(fill="x", pady=(0, 14))
        body = tk.Frame(c, bg=CARD)
        body.pack(fill="x", padx=16, pady=(0, 14))
        known = [a for _, a in HOSTS]
        self.host_var = tk.StringVar(value=host if host in known else "custom")
        for label, addr in HOSTS:
            ctk.CTkRadioButton(body, text=f"{label}  ·  {addr}", variable=self.host_var, value=addr,
                               command=self._host_changed, font=(FONT, 11), text_color=FG, fg_color=BLUE,
                               border_color=BORDER).pack(anchor="w", pady=2)
        other = tk.Frame(body, bg=CARD)
        other.pack(fill="x", pady=(2, 0))
        self.custom_var = tk.StringVar(value="" if host in known else host)
        self.custom_rb = ctk.CTkRadioButton(other, text="Diğer", variable=self.host_var,
                                            value="custom", command=self._host_changed,
                                            font=(FONT, 11), text_color=FG, fg_color=BLUE, border_color=BORDER)
        self.custom_rb.pack(side="left")
        ce = ctk.CTkEntry(other, textvariable=self.custom_var, width=170, height=26, fg_color=CARD2,
                          border_color=BORDER, text_color=FG, font=(FONT, 11), placeholder_text="IP adresi")
        ce.pack(side="left", padx=(6, 0))
        ce.bind("<KeyRelease>", lambda ev: self._custom_typed())
        self.conn_lbl = tk.Label(body, text="", fg=MUTED, bg=CARD, font=(FONT, 10, "bold"), anchor="w",
                                 justify="left", wraplength=330)
        self.conn_lbl.pack(fill="x", pady=(10, 0))

        button(side, "Çalışmasız devam  (sürüş / test)", lambda: self._open(None), height=36,
               size=11).pack(fill="x")

        self.refresh()
        self._host_changed()

    # --- calisma listesi ---
    def refresh(self):
        from projects import Project
        for w in self.list_box.winfo_children():
            w.destroy()
        projects = Project.list(self.projects_dir)
        self.count_lbl.configure(text=f"{len(projects)} çalışma" if projects else "")
        if not projects:
            tk.Label(self.list_box, text="Henüz çalışma yok.\nSağdan yeni bir çalışma oluştur; alanı çiz, planı yap.\n"
                                         "Sonra her ölçüm seferi o çalışmanın altında saklanır.",
                     fg=MUTED, bg=CARD, font=(FONT, 11), justify="left").pack(anchor="w", padx=8, pady=12)
        for p in projects:
            self._project_row(p)

    def _project_row(self, p):
        s = p.summary()
        row = ctk.CTkFrame(self.list_box, fg_color=CARD2, corner_radius=10, border_width=1, border_color=BORDER)
        row.pack(fill="x", pady=(0, 8), padx=2)
        inner = tk.Frame(row, bg=CARD2)
        inner.pack(fill="x", padx=14, pady=10)
        btn = button(inner, "Aç  →", lambda: self._open(p), kind="primary", height=34, size=11, width=90)
        btn.pack(side="right")
        txt = tk.Frame(inner, bg=CARD2)
        txt.pack(side="left", fill="x", expand=True)
        tk.Label(txt, text=p.name, fg=FG, bg=CARD2, font=(FONT, 14, "bold"), anchor="w").pack(anchor="w")
        if s["last_run"]:
            d = s["last_run"]
            runs = f"son ölçüm {d[8:10]}.{d[5:7]}.{d[:4]} {d[11:16]} · {s['runs']} sefer · {s['points']} ölçüm"
        else:
            runs = "henüz ölçüm yok"
        plan = (f"plan: {s['area_m2']:,.0f} m² · {s['lines']} hat".replace(",", " ") if s["has_plan"] and s["area_m2"]
                else "plan: hazır" if s["has_plan"] else "plan yok")
        tk.Label(txt, text=f"{plan}   ·   {runs}", fg=MUTED, bg=CARD2, font=(FONT, 10), anchor="w").pack(anchor="w")
        for w in (row, inner, txt, *txt.winfo_children()):
            w.configure(cursor="hand2")
            w.bind("<Double-Button-1>", lambda e: self._open(p))

    def create(self):
        from projects import Project
        name = self.name_var.get().strip()
        if not name:
            self.new_msg.configure(text="Önce bir ad yaz.", fg=AMBER)
            return
        try:
            p = Project.create(name, self.projects_dir)
        except (OSError, ValueError) as e:
            self.new_msg.configure(text=f"Oluşturulamadı: {e}", fg=RED)
            return
        self._open(p)

    # --- baglanti ---
    def host(self):
        h = self.host_var.get()
        return self.custom_var.get().strip() if h == "custom" else h

    def _custom_typed(self):
        self.host_var.set("custom")
        self._host_changed()

    def _host_changed(self):
        h = self.host()
        if h == self._probe_host:
            return
        if self.probe:
            self.probe.sock.close()
            self.probe = None
        self._probe_host = h
        try:
            socket.inet_aton(h)
            self.probe = Link(h, self.port)
        except (OSError, ValueError):
            self.conn_lbl.configure(text="Geçersiz adres", fg=RED)
            return
        self._t0 = time.monotonic()
        if not self._job:
            self._tick()

    def _tick(self):
        """Saniyede bir Pi'ye DISARM (gaz 0) paketi gonder, durum paketi geliyor mu bak. Komut vermez."""
        self._job = self.root.after(1000, self._tick)
        lk = self.probe
        if not lk:
            return
        try:
            lk.send(False, 0.0, 0.0)
        except OSError:
            pass
        lk.poll()
        st = lk.status
        if st and time.monotonic() - lk.last_rx < 2.5:
            gnss = ((st.get("gnss") or {}).get("pos") or {}).get("type") or "GNSS yok"
            self.conn_lbl.configure(text=f"● Pi yanıt veriyor · {'ARMED' if st.get('armed') else 'DISARMED'} · "
                                         f"{gnss}", fg=GREEN)
        else:
            waited = time.monotonic() - self._t0
            self.conn_lbl.configure(text="○ Pi'den yanıt yok (tekne kapalı ya da ağ farklı) · yine de "
                                         "çalışma açıp plan yapabilirsin" if waited > 2.5 else "… Pi aranıyor",
                                    fg=AMBER if waited > 2.5 else MUTED)

    def _open(self, project):
        if self._job:
            self.root.after_cancel(self._job)
            self._job = None
        if self.probe:
            self.probe.sock.close()
            self.probe = None
        host = self.host()
        self.destroy()
        self.on_open(project, host)


def single_instance():
    """Ikinci bir arayuz acilmasin: iki arayuz ayni Pi'ye farkli komut yollayinca tekne duruyordu (2026-12-04).
    -> kilit tutamaci (program boyunca acik kalmali) ya da None (zaten acik)."""
    if sys.platform != "win32":
        return True
    # use_last_error: ctypes.windll ile GetLastError guvenilir degil (Python arada sifirlayabiliyor)
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.CreateMutexW.restype = ctypes.c_void_p
    h = k32.CreateMutexW(None, False, "Local\\BAHR-GCS-joystick_gui")
    if ctypes.get_last_error() == 183:  # ERROR_ALREADY_EXISTS
        return None
    return h


def _clamp01(x):
    return 0.0 if x < 0 else 1.0 if x > 1 else x


def _ease_out(x):
    return 1 - (1 - _clamp01(x)) ** 3


def _ease_in_out(x):
    x = _clamp01(x)
    return x * x * (3 - 2 * x)


def _mix(c1, c2, k):
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    k = _clamp01(k)
    return "#%02x%02x%02x" % tuple(round(a[i] + (b[i] - a[i]) * k) for i in range(3))


def _with_alpha(im, a):
    if a >= 0.999:
        return im
    r = im.copy()
    r.putalpha(im.getchannel("A").point(lambda v: int(v * a)))
    return r


class Splash(tk.Canvas):
    """Acilis animasyonu (~4.3 s; tikla / tus: gec): sonar darbesi, katamaran asagidan suzulur, sonar halkalari,
    tekne kuculup yukari cikar, BAHR yazisi tarama cizgisiyle soldan belirir, GCS ve alt baslik, sonra tam boy tarama cizgisi ekrani siler.
    Bitince on_done(). Varliklar (assets) yoksa hemen on_done()."""
    END = 4.3  # 4.25'te cikis taramasi biter

    def __init__(self, root, on_done):
        super().__init__(root, bg=BG, highlightthickness=0, cursor="hand2")
        self.root, self.on_done, self._done = root, on_done, False
        self.boat0, self.word0, self.gcs0 = load_asset("boat.png"), load_asset("wordmark.png"), load_asset("gcs.png")
        self.ok = None not in (self.boat0, self.word0, self.gcs0)
        self._t0, self._imgs, self._keys = None, {}, {}
        self.bind("<Button-1>", lambda e: self.finish())
        self._kb = root.bind("<Key>", lambda e: self.finish(), add="+")

    def start(self):
        if not self.ok:
            self.finish()
            return
        self.pack(fill="both", expand=True)
        self.after(30, self._frame)

    def finish(self):
        if self._done:
            return
        self._done = True
        try:
            self.root.unbind("<Key>", self._kb)
        except tk.TclError:
            pass
        self.destroy()
        self.on_done()

    def _layout(self, W, H):
        self.W, self.H, self.cx, self.cy = W, H, W / 2, H / 2
        self.b_big = 0.30 * H                       # ortadaki buyuk tekne
        self.b_small = 0.15 * H                     # son yerlesimde yazinin ustunde
        ww = min(0.46 * W, 1.15 * H)
        self.word = self.word0.resize((round(ww), round(ww * self.word0.height / self.word0.width)))
        g = self.gcs0.resize(self.word.size)
        self.gbox = g.getchannel("A").getbbox() or (0, 0, 1, 1)
        self.gcs = g.crop(self.gbox)
        ww, wh = self.word.size
        gap, tag = 0.015 * H, 34
        top = (H - (self.b_small + gap + wh + tag)) / 2
        self.boat_fy = top + self.b_small / 2
        self.wx, self.wy = (W - ww) / 2, top + self.b_small + gap
        k = self.b_big / self.boat0.height
        self.boat = self.boat0.resize((round(self.boat0.width * k), round(self.b_big)))
        # cizim sirasi: yazi + ortusu, halkalar, GCS, tekne, metinler, cikis ortusu, tarama cizgisi.
        # Buyuk yazi resmi bir kez olusturulur (her karede yeni PhotoImage ~300 ms takiliyordu); acilmasi ustundeki
        # zemin renkli ortunun saga cekilmesiyle.
        self._imgs["word"] = to_photo(self.word)
        self.create_image(self.wx, self.wy, anchor="nw", image=self._imgs["word"])
        self.cover_w = self.create_rectangle(self.wx - 2, self.wy - 2, self.wx + ww + 2, self.wy + wh + 2, fill=BG,
                                             outline="")
        # halkalar ortunun ustunde (yoksa yazi alaninda kesik gorunuyorlar)
        self.rings = [self.create_oval(0, 0, 0, 0, outline=BG, width=2, state="hidden") for _ in range(4)]
        self.i_gcs = self.create_image(self.wx + self.gbox[0], self.wy + self.gbox[1], anchor="nw")
        self.i_boat = self.create_image(self.cx, self.cy, anchor="center")
        self.t_tag = self.create_text(self.cx, self.wy + wh + 14, text="HYDROGRAPHIC RECONNAISSANCE",
                                      fill=BG, font=(FONT, 12, "bold"))
        self.t_skip = self.create_text(W - 24, H - 20, anchor="se", text="geçmek için tıkla", fill=BG,
                                       font=(FONT, 9))
        self.cover_all = self.create_rectangle(0, 0, 0, 0, fill=BG, outline="", state="hidden")
        self.scan = [self.create_line(0, 0, 0, 0, fill=c, width=w, state="hidden")
                     for c, w in (("#1f4f8f", 9), (BLUE, 4), ("#cfe3ff", 2))]

    def _frame(self):
        if self._done:
            return
        if self._t0 is None:
            W, H = self.winfo_width(), self.winfo_height()
            if W < 300 or H < 300:  # pencere henuz buyumedi (1.5 s'de buyumezse animasyonsuz gec)
                self._wait = getattr(self, "_wait", 0) + 1
                if self._wait > 50:
                    self.finish()
                else:
                    self.after(30, self._frame)
                return
            self._layout(W, H)
            self._t0 = time.monotonic()
        t = time.monotonic() - self._t0
        self._draw(t)
        if t >= self.END:
            self.finish()
            return
        self.after(15, self._frame)

    def _set_img(self, item, name, key, make):
        if self._keys.get(name) == key:
            return
        self._keys[name] = key
        im = make()
        if im is None:
            self.itemconfigure(item, image="")
            return
        self._imgs[name] = to_photo(im)
        self.itemconfigure(item, image=self._imgs[name])

    def _draw(self, t):
        H = self.H
        q = lambda a: round(_clamp01(a) * 24) / 24  # noqa: E731  alfa adimlari: gereksiz yeniden cizim yok

        # sonar halkalari: ilk darbe + tekne gelince uc darbe
        for item, (s, d, rmax) in zip(self.rings, ((0.0, 1.1, 0.55 * H), (0.95, 1.2, 0.40 * H),
                                                   (1.25, 1.2, 0.40 * H), (1.55, 1.2, 0.40 * H))):
            p = (t - s) / d
            if 0 <= p <= 1:
                r = 8 + rmax * _ease_out(p)
                self.coords(item, self.cx - r, self.cy - r, self.cx + r, self.cy + r)
                self.itemconfigure(item, state="normal", outline=_mix(BLUE, BG, p ** 0.8),
                                   width=max(1, round(3 * (1 - p) + 1)))
            else:
                self.itemconfigure(item, state="hidden")

        # tekne: asagidan suzulur (0.3-1.4 s), sonra kuculup yazinin ustune cikar (1.9-2.6 s)
        p1, p2 = _ease_out((t - 0.3) / 1.1), _ease_in_out((t - 1.9) / 0.7)
        y = self.cy + 0.22 * H * (1 - p1)
        y += (self.boat_fy - self.cy) * p2
        h = round(self.b_big + (self.b_small - self.b_big) * p2)
        a = q((t - 0.3) / 0.6)
        self.coords(self.i_boat, self.cx, y)

        def boat_img():
            if a <= 0:
                return None
            im = self.boat if h == self.boat.height else self.boat.resize(
                (max(1, round(self.boat.width * h / self.boat.height)), h))
            return _with_alpha(im, a)
        self._set_img(self.i_boat, "boat", (h, a), boat_img)

        # BAHR: soldan saga tarama ile belirir (2.15-2.95 s)
        p3 = _ease_in_out((t - 2.15) / 0.8)
        ww, wh = self.word.size
        xe = self.wx + ww * p3
        if p3 < 1:
            self.coords(self.cover_w, xe, self.wy - 2, self.wx + ww + 2, self.wy + wh + 2)
        elif self._keys.get("cover_w") is None:
            self._keys["cover_w"] = 1
            self.itemconfigure(self.cover_w, state="hidden")

        # GCS + alt baslik + gec ipucu
        ag = q((t - 2.85) / 0.5)
        self._set_img(self.i_gcs, "gcs", ag, lambda: _with_alpha(self.gcs, ag) if ag > 0 else None)
        self.itemconfigure(self.t_tag, fill=_mix(BG, MUTED, (t - 3.1) / 0.5))
        self.itemconfigure(self.t_skip, fill=_mix(BG, "#3a4556", t / 0.6))

        # cikis: tum ekrani soldan saga tarayan cizgi her seyi siler (3.75-4.25 s)
        p4 = _ease_in_out((t - 3.75) / 0.5)
        if p4 > 0:
            self.itemconfigure(self.cover_all, state="normal")
            self.coords(self.cover_all, -2, -2, self.W * p4, H + 2)
        # tarama cizgisi: yazi acilirken yazinin yuksekliginde, cikista tam boy
        if 0 < p3 < 1:
            line = (xe, self.wy + 6, xe, self.wy + wh - 6)
        elif 0 < p4 < 1:
            line = (self.W * p4, 0, self.W * p4, H)
        else:
            line = None
        for ln in self.scan:
            if line:
                self.coords(ln, *line)
            self.itemconfigure(ln, state="normal" if line else "hidden")


def main():
    lock = single_instance()
    if lock is None:
        import tkinter.messagebox as mb
        r = tk.Tk()
        r.withdraw()
        mb.showwarning("BAHR-GCS", "Arayüz zaten açık.\n\nİki arayüz aynı tekneye komut gönderirse tekne durur; "
                                   "açık olan pencereyi kullan (görev çubuğunda).")
        r.destroy()
        return
    ap = argparse.ArgumentParser(description="BAHR joystick arayuzu")
    ap.add_argument("--host", default="10.43.0.1", help="Pi adresi (kablo: 10.43.0.1, ev Wi-Fi: 192.168.3.14)")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--kanallar", action="store_true", help="joystick kanal penceresini acilista ac")
    ap.add_argument("--map", choices=("tk", "leaflet"), default="leaflet",
                    help="harita altyapisi: leaflet (WebView2, varsayilan; plan duzenleme) ya da tk")
    ap.add_argument("--no-log", action="store_true", help="oturum kaydini kapat (logs/sessions)")
    ap.add_argument("--no-start", action="store_true", help="acilis ekranini atla (calismasiz)")
    ap.add_argument("--no-splash", action="store_true", help="acilis animasyonunu atla")
    args = ap.parse_args()
    ctk.set_appearance_mode("dark")
    log_dir = None if args.no_log else os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs",
                                                     "sessions")
    if sys.platform == "win32":
        try:  # gorev cubugunda python degil BAHR simgesi
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("BAHR.GCS")
        except (AttributeError, OSError):
            pass
    root = ctk.CTk()
    root.title("BAHR-GCS")
    set_app_icon(root)
    holder = {}

    def start(project, chosen):
        holder["host"] = chosen
        holder["app"] = App(root, Link(chosen, args.port), map_backend=args.map,
                            log_dir=os.path.normpath(log_dir) if log_dir else None, project=project)
        if args.kanallar:
            holder["app"].open_channels()

    def after_splash():
        if args.no_start:
            start(None, args.host)
        else:
            StartScreen(root, args.host, args.port, start).pack(fill="both", expand=True)

    if not args.no_start:
        try:
            root.after(0, lambda: root.state("zoomed"))
        except tk.TclError:
            pass
    if args.no_splash or args.no_start:  # --no-start: hizli test / gelistirme acilisi
        after_splash()
    else:
        root.configure(fg_color=BG)
        Splash(root, after_splash).start()
    root.mainloop()
    app = holder.get("app")
    if app and app.go_home_requested:
        # ⌂: acilis ekranina yeni bir suretle don. Ayni surecte ikinci Tk koku acilinca onbellekteki simgeler
        # eski koke bagli kaliyor ("image pyimage3 doesn't exist"). Kilit once birakilir, yoksa yeni surec
        # "arayuz zaten acik" der.
        import subprocess
        if sys.platform == "win32" and lock not in (None, True):
            ctypes.WinDLL("kernel32").CloseHandle(ctypes.c_void_p(lock))
        cmd = [sys.executable, os.path.abspath(__file__), "--host", holder["host"], "--port", str(args.port),
               "--map", args.map, "--no-splash"] + (["--no-log"] if args.no_log else [])
        subprocess.Popen(cmd, cwd=os.path.dirname(os.path.abspath(__file__)))


if __name__ == "__main__":
    main()
