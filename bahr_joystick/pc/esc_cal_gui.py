"""BAHR - ESC notr / olu bolge bulma penceresi (laptop tarafi).

Pi'de esc_cal_server.py calisirken ac. Kanal sec, degeri +/- dugmeleri veya
ok tuslariyla adim adim degistir; motor donmeye basladiginda "ileri basladi" /
"geri basladi" ile kaydet. Pencere notr ve olu bolgeyi hesaplar.

Kisayollar: sag/sol ok = +/-5 us, yukari/asagi ok = +/-1 us, BOSLUK = notre don.
Calistirma:  py esc_cal_gui.py --host 192.168.3.14
"""
import argparse
import json
import tkinter as tk

from joystick_gui import AMBER, BG, BLUE, FG, GREEN, MUTED, RED, Link

HARD_MIN, HARD_MAX = 1300, 1700
SEND_HZ = 10


class CalLink(Link):
    def send_cal(self, ch, us):
        self.seq += 1
        msg = {"sid": self.sid, "seq": self.seq, "ch": ch, "us": us}
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.addr)
        except OSError:
            pass


class App:
    def __init__(self, root, link, neutral):
        self.root, self.link, self.neutral = root, link, neutral
        self.ch = tk.IntVar(value=0)
        self.us = neutral
        self.marks = {0: {"fwd": None, "rev": None}, 1: {"fwd": None, "rev": None}}

        root.title("BAHR ESC Kalibrasyon")
        root.configure(bg=BG)
        root.resizable(False, False)
        font = ("Segoe UI", 10)

        top = tk.Frame(root, bg=BG)
        top.pack(fill="x", padx=16, pady=(14, 6))
        tk.Label(top, text="ESC Kalibrasyon", fg=FG, bg=BG, font=("Segoe UI", 15, "bold")).pack(side="left")
        self.link_lbl = tk.Label(top, text="● BAĞLANTI YOK", fg=RED, bg=BG, font=("Segoe UI", 10, "bold"))
        self.link_lbl.pack(side="right")

        chs = tk.Frame(root, bg=BG)
        chs.pack(fill="x", padx=16)
        for val, text in ((0, "Sol motor (pin 12)"), (1, "Sağ motor (pin 35)")):
            tk.Radiobutton(chs, text=text, variable=self.ch, value=val, command=self.change_channel,
                           fg=FG, bg=BG, selectcolor="#2d333b", activebackground=BG, activeforeground=FG,
                           font=font).pack(side="left", padx=(0, 16))

        self.value_lbl = tk.Label(root, text="", fg=FG, bg=BG, font=("Consolas", 40, "bold"))
        self.value_lbl.pack(pady=(12, 0))
        self.diff_lbl = tk.Label(root, text="", fg=MUTED, bg=BG, font=("Segoe UI", 11))
        self.diff_lbl.pack()
        self.pi_lbl = tk.Label(root, text="", fg=MUTED, bg=BG, font=("Segoe UI", 9))
        self.pi_lbl.pack(pady=(2, 8))

        steps = tk.Frame(root, bg=BG)
        steps.pack(padx=16, pady=4)
        for d in (-10, -5, -1):
            self._btn(steps, f"{d}", lambda d=d: self.nudge(d)).pack(side="left", padx=2)
        self._btn(steps, "NÖTR", self.to_neutral, bg=BLUE).pack(side="left", padx=8)
        for d in (1, 5, 10):
            self._btn(steps, f"+{d}", lambda d=d: self.nudge(d)).pack(side="left", padx=2)

        marks = tk.Frame(root, bg=BG)
        marks.pack(padx=16, pady=(10, 4))
        self._btn(marks, "◀ Geri başladı", lambda: self.mark("rev"), bg=AMBER, width=16).pack(side="left", padx=4)
        self._btn(marks, "İleri başladı ▶", lambda: self.mark("fwd"), bg=GREEN, width=16).pack(side="left", padx=4)

        self.result = tk.Label(root, text="", fg=FG, bg=BG, font=("Consolas", 10), justify="left", anchor="w")
        self.result.pack(fill="x", padx=16, pady=(10, 14))

        root.bind("<Right>", lambda e: self.nudge(5))
        root.bind("<Left>", lambda e: self.nudge(-5))
        root.bind("<Up>", lambda e: self.nudge(1))
        root.bind("<Down>", lambda e: self.nudge(-1))
        root.bind("<space>", lambda e: self.to_neutral())
        root.protocol("WM_DELETE_WINDOW", self.quit)
        self.refresh()
        self.tick()

    def _btn(self, parent, text, cmd, bg="#2d333b", width=5):
        return tk.Button(parent, text=text, command=cmd, width=width, font=("Segoe UI", 11, "bold"),
                         bg=bg, fg="white" if bg != "#2d333b" else FG, relief="flat", activebackground="#3a414a")

    def change_channel(self):
        self.us = self.neutral  # kanal degisince once notre don
        self.refresh()

    def nudge(self, d):
        self.us = max(HARD_MIN, min(HARD_MAX, self.us + d))
        self.refresh()

    def to_neutral(self):
        self.us = self.neutral
        self.refresh()

    def mark(self, which):
        self.marks[self.ch.get()][which] = self.us
        self.refresh()

    def refresh(self):
        self.value_lbl.configure(text=f"{self.us} µs")
        d = self.us - self.neutral
        self.diff_lbl.configure(text=f"{d:+d} µs   {'ileri' if d > 0 else 'geri' if d < 0 else 'nötr'}",
                                fg=GREEN if d > 0 else AMBER if d < 0 else MUTED)
        lines = []
        for ch, name in ((0, "Sol"), (1, "Sağ")):
            m = self.marks[ch]
            fwd, rev = m["fwd"], m["rev"]
            line = f"{name}:  geri başlangıç {rev or '—':>5}   ileri başlangıç {fwd or '—':>5}"
            if fwd and rev:
                line += f"\n      → nötr ≈ {round((fwd + rev) / 2)} µs, ölü bölge ≈ ±{(fwd - rev) // 2} µs"
            lines.append(line)
        self.result.configure(text="\n".join(lines))

    def tick(self):
        self.link.poll()
        self.link.send_cal(self.ch.get(), self.us)
        st = self.link.status if self.link.alive() else None
        if st:
            self.link_lbl.configure(text="● BAĞLI", fg=GREEN)
            self.pi_lbl.configure(text=f"Pi uyguluyor: sol {st['left_us']} µs · sağ {st['right_us']} µs · mod: {st['mode']}")
        else:
            self.link_lbl.configure(text="● BAĞLANTI YOK", fg=RED)
            self.pi_lbl.configure(text="Pi'den yanıt yok. esc_cal_server.py çalışıyor mu?")
        self.root.after(1000 // SEND_HZ, self.tick)

    def quit(self):
        for _ in range(3):
            self.link.send_cal(self.ch.get(), self.neutral)
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description="BAHR ESC kalibrasyon penceresi")
    ap.add_argument("--host", default="10.43.0.1")
    ap.add_argument("--port", type=int, default=5006)
    ap.add_argument("--neutral-us", type=int, default=1500)
    args = ap.parse_args()
    root = tk.Tk()
    App(root, CalLink(args.host, args.port), args.neutral_us)
    root.mainloop()


if __name__ == "__main__":
    main()
