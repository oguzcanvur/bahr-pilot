import json
import os
import socket
import sys
import tempfile
import threading
import time
import unittest
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(HERE, "..", "..", "pi"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))

import fake_caster  # noqa: E402
from ntrip_client import (Dechunker, NtripClient, RtcmForwarder, build_gga, build_request,  # noqa: E402
                          explain_refusal)
from rtcm3 import Rtcm3Framer, msg_type  # noqa: E402
from rtcm_rx import RtcmReceiver  # noqa: E402

USER, PASSWORD = "u-test", "p-test-not-real"


def wait(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


class Caster:
    """tools/fake_caster.py'nin serve()'u ile yerel caster; istekleri ve GGA'lari kaydeder."""

    def __init__(self, v2=False, mount="TEST", reply=None):
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.port = self.srv.getsockname()[1]
        self.requests, self.ggas = [], []
        self.v2, self.mount, self.reply = v2, mount, reply
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                conn, addr = self.srv.accept()
            except OSError:
                return
            threading.Thread(target=self._serve, args=(conn, addr), daemon=True).start()

    def _serve(self, conn, addr):
        if self.reply is not None:  # ret cevabi
            with conn:
                self.requests.append(conn.recv(4096))
                conn.sendall(self.reply)
            return
        rec = self

        class Spy:  # fake_caster.serve'un gordugu soketi saran casus: istek ve GGA'yi kaydeder
            def __init__(self, c):
                self.c = c

            def recv(self, n):
                d = self.c.recv(n)
                if d.startswith(b"GET"):
                    rec.requests.append(d)
                elif d.startswith(b"$GPGGA"):
                    rec.ggas.append(d)
                return d

            def __getattr__(self, k):
                return getattr(self.c, k)

            def __enter__(self):
                return self

            def __exit__(self, *a):
                self.c.close()

        fake_caster.serve(Spy(conn), addr, self.mount, self.v2, quiet=True, interval=0.2)

    def close(self):
        self.srv.close()


class GgaTest(unittest.TestCase):
    def test_gga_format_and_checksum(self):
        t = datetime(2026, 11, 5, 12, 34, 56, 780000, tzinfo=timezone.utc)
        g = build_gga(39.8320001, 32.833, 850.0, 29, now=t)
        self.assertTrue(g.startswith("$GPGGA,123456.78,3949.9200,N,03249.9800,E,1,12,1.0,850.0,M"))
        body, cs = g[1:].strip().split("*")
        x = 0
        for ch in body:
            x ^= ord(ch)
        self.assertEqual(int(cs, 16), x)
        self.assertTrue(g.endswith("\r\n"))
        self.assertIn(",S,", build_gga(-1.5, -2.25, now=t))
        self.assertIn(",W,", build_gga(-1.5, -2.25, now=t))


class ProtocolTest(unittest.TestCase):
    def test_requests(self):
        v1 = build_request("h", "MP", "a", "b", 1).decode()
        self.assertTrue(v1.startswith("GET /MP HTTP/1.0\r\n"))
        self.assertIn("Authorization: Basic YTpi\r\n", v1)  # base64("a:b")
        v2 = build_request("h", "MP", "", "", 2).decode()
        self.assertIn("Ntrip-Version: Ntrip/2.0", v2)
        self.assertNotIn("Authorization", v2)
        self.assertTrue(v2.endswith("\r\n\r\n"))

    def test_dechunker_split_everywhere(self):
        payload = bytes(range(256)) * 5
        wire = fake_caster.chunk(payload[:700]) + fake_caster.chunk(payload[700:])
        for step in (1, 3, 7, 64, len(wire)):
            d, out = Dechunker(), bytearray()
            for i in range(0, len(wire), step):
                out += d.feed(wire[i:i + step])
            self.assertEqual(bytes(out), payload)

    def test_refusal_messages_hide_credentials(self):
        self.assertIn("401", explain_refusal(b"HTTP/1.1 401 Unauthorized\r\nWWW-Authenticate: x"))
        self.assertIn("mount point", explain_refusal(b"SOURCETABLE 200 OK"))


class EndToEndTest(unittest.TestCase):
    """sahte caster -> NtripClient -> RtcmForwarder -UDP-> RtcmReceiver -> sahte seri port."""

    def run_chain(self, v2):
        caster = Caster(v2=v2)
        port_bytes = bytearray()

        class FakeGnss:
            def write(self, b):
                port_bytes.extend(b)
                return True

        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.bind(("127.0.0.1", 0))
        rx = RtcmReceiver(FakeGnss(), sock=udp)
        fwd = RtcmForwarder("127.0.0.1", udp.getsockname()[1])
        cl = NtripClient("127.0.0.1", caster.port, "TEST", USER, PASSWORD, fwd.send, version=2 if v2 else 1)
        cl.set_position(39.83, 32.83, 850.0, 20)
        cl.start()
        try:
            self.assertTrue(wait(lambda: cl.stats()["frames"] >= 10 and rx.latest()["frames"] >= 10), cl.stats())
            self.assertTrue(wait(lambda: caster.ggas))
            s = cl.stats()
            self.assertEqual(s["state"], "bağlı")
            self.assertEqual({k for k in s["types"]}, {1005, 1074, 1084, 1094, 1124})
            self.assertLess(s["age"], 2)
            # Pi tarafina gelen her bayt gecerli cerceve; seri porta yazilan akista bozuk cerceve yok
            fr = Rtcm3Framer()
            frames = fr.feed(bytes(port_bytes))
            self.assertEqual((fr.bad, fr.skipped, len(fr._buf)), (0, 0, 0))
            self.assertGreaterEqual(len(frames), 10)
            self.assertEqual(msg_type(frames[0]), 1005)
            req = caster.requests[0].decode()
            self.assertIn("GET /TEST HTTP/1.1" if v2 else "GET /TEST HTTP/1.0", req)
            self.assertTrue(caster.ggas[0].startswith(b"$GPGGA,"))
            self.assertNotIn(PASSWORD, repr(cl))
        finally:
            cl.stop()
            rx.stop()
            fwd.close()
            caster.close()

    def test_v1(self):
        self.run_chain(v2=False)

    def test_v2_chunked(self):
        self.run_chain(v2=True)

    def test_wrong_credentials_reported(self):
        caster = Caster(reply=b"HTTP/1.1 401 Unauthorized\r\n\r\n")
        cl = NtripClient("127.0.0.1", caster.port, "TEST", USER, PASSWORD, lambda f: None)
        cl.start()
        try:
            self.assertTrue(wait(lambda: "401" in cl.stats()["error"]))
            self.assertNotIn(PASSWORD, cl.stats()["error"])
            self.assertEqual(cl.stats()["frames"], 0)
        finally:
            cl.stop()
            caster.close()

    def test_wrong_mount_reported(self):
        caster = Caster(mount="OTHER")
        cl = NtripClient("127.0.0.1", caster.port, "TEST", USER, PASSWORD, lambda f: None)
        cl.start()
        try:
            self.assertTrue(wait(lambda: "mount point" in cl.stats()["error"]), cl.stats())
        finally:
            cl.stop()
            caster.close()


class GuiSettingsTest(unittest.TestCase):
    def test_credentials_never_saved(self):
        try:
            import joystick_gui as g
        except ImportError as e:  # customtkinter yoksa
            self.skipTest(str(e))
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "BAHR", "ntrip.json")
            g.save_ntrip_settings({"host": "caster.example", "port": 2101, "mount": "MP", "version": 2,
                                   "user": USER, "password": PASSWORD}, path)
            with open(path, encoding="utf-8") as f:
                raw = f.read()
            self.assertNotIn(PASSWORD, raw)
            self.assertNotIn(USER, raw)
            self.assertEqual(json.loads(raw), {"host": "caster.example", "port": "2101", "mount": "MP",
                                               "version": "2"})
            self.assertEqual(g.load_ntrip_settings(path)["mount"], "MP")
            self.assertEqual(g.load_ntrip_settings(os.path.join(d, "yok.json"))["port"], "2101")

    def test_rtk_chip(self):
        try:
            import joystick_gui as g
        except ImportError as e:
            self.skipTest(str(e))
        self.assertEqual(g.rtk_chip(None)[0], "—")
        self.assertEqual(g.rtk_chip({"age": None})[0], "YOK")
        self.assertEqual(g.rtk_chip({"age": 1.2}), ("1 s", g.GREEN))
        self.assertEqual(g.rtk_chip({"age": 12})[1], g.AMBER)
        self.assertEqual(g.rtk_chip({"age": 300}), ("ESKİ", g.RED))


if __name__ == "__main__":
    unittest.main()
