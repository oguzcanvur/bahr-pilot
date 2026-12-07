"""2026-12-04 'tekne armliyken durup kaliyor' hatalari icin: gonderici is parcacigi ve kisayollar."""
import json
import os
import socket
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import joystick_gui as g  # noqa: E402


class FakePi:
    """Komut paketlerini dinleyen UDP soketi."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.port = self.sock.getsockname()[1]

    def collect(self, seconds):
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                out.append((time.monotonic(), json.loads(self.sock.recvfrom(65535)[0])))
            except socket.timeout:
                pass
        return out


class SenderTest(unittest.TestCase):
    def setUp(self):
        self.pi = FakePi()
        self.link = g.Link("127.0.0.1", self.pi.port)
        self.link.STALE_ZERO_S, self.link.STALE_STOP_S = 0.3, 1.0  # test icin kisa
        self.link.start_sender()

    def tearDown(self):
        self.link.stop_sender()
        self.pi.sock.close()

    def test_keeps_sending_while_gui_is_busy(self):
        self.link.set_command(True, 0.5, -0.2, False, None, None)
        pk = self.pi.collect(0.25)
        self.assertGreaterEqual(len(pk), 3)
        self.assertTrue(all(p["arm"] and p["thr"] == 0.5 for _, p in pk))
        gaps = [b[0] - a[0] for a, b in zip(pk, pk[1:])]
        self.assertLess(max(gaps), 0.15)

    def test_stale_command_zeroes_throttle_then_stops(self):
        self.link.set_command(True, 0.6, 0.3, False, None, {"id": "g1", "run": True})
        pk = self.pi.collect(1.6)  # arayuz hic guncellemiyor
        t0 = pk[0][0]
        late = [p for t, p in pk if 0.45 < t - t0 < 0.9]
        self.assertTrue(late, "0.3 s sonra da gonderilmeli")
        for p in late:  # bayat joystick: gaz/donus sifir, arm ve gorev surer
            self.assertEqual((p["thr"], p["yaw"], p["arm"], p["mission"]["run"]), (0.0, 0.0, True, True))
        self.assertFalse([p for t, p in pk if t - t0 > 1.2], "1 s'den sonra gonderim durmali (Pi emniyeti)")

    def test_fresh_command_resumes(self):
        self.link.set_command(True, 0.4, 0.0)
        self.pi.collect(0.6)
        self.link.set_command(True, 0.4, 0.0)
        pk = self.pi.collect(0.15)
        self.assertTrue(pk and pk[-1][1]["thr"] == 0.4)


class ShortcutTest(unittest.TestCase):
    def test_typing_in_entry_is_not_a_shortcut(self):
        import tkinter as tk
        root = tk.Tk()
        try:
            e = tk.Entry(root)
            b = tk.Canvas(root)

            class Ev:
                pass
            ev = Ev()
            ev.widget = e
            self.assertTrue(g.App._typing(ev))
            ev.widget = b
            self.assertFalse(g.App._typing(ev))
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
