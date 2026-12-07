import os
import socket
import sys
import threading
import time
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from rtcm3 import Rtcm3Framer, crc24q, make_frame, msg_type, pack_datagrams  # noqa: E402
from rtcm_rx import RtcmReceiver  # noqa: E402


def body(t, n):
    return bytes([(t >> 4) & 0xFF, (t & 0x0F) << 4]) + bytes((i * 7 + t) & 0xFF for i in range(n - 2))


F1005, F1074, F1124 = make_frame(body(1005, 19)), make_frame(body(1074, 300)), make_frame(body(1124, 1023))


class Crc24qTest(unittest.TestCase):
    def test_check_value(self):
        self.assertEqual(crc24q(b"123456789"), 0xCDE703)  # CRC-24Q standart kontrol degeri

    def test_known_frame(self):
        # RTKLIB/u-blox ornegi: bos 1005 olmayan, 0 uzunluklu cerceve D3 00 00 + CRC 47 EA 4B
        self.assertEqual(make_frame(b""), bytes.fromhex("d3000047ea4b"))


class FramerTest(unittest.TestCase):
    def test_types_and_lengths(self):
        self.assertEqual([msg_type(f) for f in (F1005, F1074, F1124)], [1005, 1074, 1124])
        self.assertEqual(len(F1124), 1029)
        with self.assertRaises(ValueError):
            make_frame(bytes(1024))

    def test_byte_by_byte(self):
        fr = Rtcm3Framer()
        out = []
        for b in F1005 + F1074 + F1124:
            out += fr.feed(bytes((b,)))
        self.assertEqual(out, [F1005, F1074, F1124])
        self.assertEqual((fr.bad, fr.skipped), (0, 0))

    def test_garbage_and_false_sync(self):
        # caster metni, sahte 0xD3 (uzunluk ust bitleri dolu) ve yarim cerceve arada
        stream = b"ICY junk\r\n" + b"\xd3\xff\x00" + F1005 + b"\xd3\x00\x05abc" + F1074
        out = Rtcm3Framer().feed(stream)
        self.assertEqual(out, [F1005, F1074])

    def test_bad_crc_rejected(self):
        broken = bytearray(F1074)
        broken[50] ^= 0x01
        fr = Rtcm3Framer()
        self.assertEqual(fr.feed(bytes(broken) + F1005), [F1005])
        self.assertGreaterEqual(fr.bad, 1)

    def test_pack_datagrams_never_splits(self):
        frames = [F1005, F1074, F1124, F1074, F1005] * 3
        dgs = pack_datagrams(frames, limit=1400)
        self.assertTrue(all(len(d) <= 1400 for d in dgs))
        rebuilt = []
        for d in dgs:  # her paket kendi basina tam cerceve verir
            fr = Rtcm3Framer()
            rebuilt += fr.feed(d)
            self.assertFalse(fr._buf)
        self.assertEqual(rebuilt, frames)


class FakeWriter:
    def __init__(self, ok=True):
        self.data, self.ok = bytearray(), ok

    def write(self, b):
        if self.ok:
            self.data += b
        return self.ok


class ReceiverTest(unittest.TestCase):
    def setUp(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", 0))

    def test_udp_to_writer(self):
        w = FakeWriter()
        rx = RtcmReceiver(w, sock=self.s)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            frames = [F1005, F1074, F1124]
            for d in pack_datagrams(frames):
                tx.sendto(d, self.s.getsockname())
            tx.sendto(b"\xd3\x00\x10garbage", self.s.getsockname())  # bozuk paket yazilmamali
            deadline = time.monotonic() + 3
            while (len(w.data) < sum(map(len, frames)) or rx.bad < 1) and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertEqual(bytes(w.data), b"".join(frames))
            st = rx.latest()
            self.assertEqual((st["frames"], st["bad"], st["dropped"]), (3, 1, 0))
            self.assertEqual(st["types"], {"1005": 1, "1074": 1, "1124": 1})
            self.assertLess(st["age"], 3)
            self.assertGreater(st["bps"], 0)
        finally:
            tx.close()
            rx.stop()

    def test_port_closed_counts_dropped(self):
        rx = RtcmReceiver(FakeWriter(ok=False), sock=self.s)
        try:
            rx.handle(F1005 + F1074, ("127.0.0.1", 1))
            st = rx.latest()
            self.assertEqual((st["frames"], st["dropped"], st["age"]), (0, 2, None))
        finally:
            rx.stop()


class FakeSerial:
    """pyserial yerine: GnssReader'in actigi tek port. readline satir kuyrugundan okur."""
    opened = []

    def __init__(self, port, baud, timeout=None, write_timeout=None):
        self.lines, self.written = [], bytearray()
        FakeSerial.opened.append(self)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def readline(self):
        if self.lines:
            return self.lines.pop(0)
        time.sleep(0.01)
        return b""

    def write(self, b):
        self.written += b
        return len(b)


class SharedSerialTest(unittest.TestCase):
    def test_rtcm_written_to_reader_port(self):
        FakeSerial.opened.clear()
        fake_mod = types.ModuleType("serial")
        fake_mod.Serial = FakeSerial
        old = sys.modules.get("serial")
        sys.modules["serial"] = fake_mod
        try:
            from gnss_reader import GnssReader
            from test_gnss import BESTPOS
            g = GnssReader("/dev/fake")
            deadline = time.monotonic() + 2
            while not FakeSerial.opened and time.monotonic() < deadline:
                time.sleep(0.01)
            port = FakeSerial.opened[0]
            port.lines.append((BESTPOS + "\r\n").encode())
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.bind(("127.0.0.1", 0))
            rx = RtcmReceiver(g, sock=s)
            try:
                rx.handle(F1005 + F1074)
                self.assertEqual(bytes(port.written), F1005 + F1074)
                self.assertEqual(g.written, len(F1005 + F1074))
                time.sleep(0.1)
                self.assertTrue(g.latest()["link"])     # okuma ayni porttan suruyor
                self.assertEqual(len(FakeSerial.opened), 1)  # port bir kez acildi
            finally:
                rx.stop()
        finally:
            if old is None:
                sys.modules.pop("serial", None)
            else:
                sys.modules["serial"] = old


if __name__ == "__main__":
    unittest.main()
