"""RTK duzeltme alicisi (Pi tarafi): PC'deki NTRIP istemcisinden UDP ile gelen RTCM3
cercevelerini dogrular ve GNSS'in seri portuna yazar.

  PC ntrip_client.py --UDP 5006--> RtcmReceiver --GnssReader.write()--> GNSS (ayni seri port)

Kendi is parcaciginda calisir; motor dongusunu bekletmez. Seri portu kendisi ACMAZ:
GnssReader'in zaten actigi portu paylasir (portu iki kez acmak yok).
Her UDP paketi yalnizca tam cerceveler icerir; CRC'si tutmayan cerceve yazilmaz.
"""
import socket
import threading
import time
from collections import deque

from rtcm3 import Rtcm3Framer, msg_type

DEFAULT_PORT = 5006


class RtcmReceiver:
    def __init__(self, writer, port=DEFAULT_PORT, bind="0.0.0.0", sock=None):
        """writer: write(bytes) -> bool olan nesne (GnssReader). sock: testler icin hazir soket."""
        self.writer = writer
        self._lock = threading.Lock()
        self.frames = 0          # yazilan cerceve
        self.bad = 0             # icinde CRC'si tutmayan ya da yarim cerceve olan paket
        self.dropped = 0         # port kapali oldugu icin yazilamayan cerceve
        self.bytes_in = 0
        self.types = {}
        self.source = None
        self._t_last = None      # son yazilan cercevenin zamani (monotonic)
        self._win = deque()      # (t, bayt) son 5 sn
        self._stop = threading.Event()
        if sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind((bind, port))
        sock.settimeout(0.5)
        self.sock = sock
        self._thread = threading.Thread(target=self._run, daemon=True, name="rtcm-rx")
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(2.0)
        self.sock.close()

    def _run(self):
        while not self._stop.is_set():
            try:
                data, addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                time.sleep(0.2)
                continue
            self.handle(data, addr)

    def handle(self, data, addr=None):
        framer = Rtcm3Framer()  # paket bagimsiz: kayip bir paket sonrakini bozmasin
        frames = framer.feed(data)
        now = time.monotonic()
        with self._lock:
            self.bytes_in += len(data)
            if framer.bad or framer.skipped or framer._buf:  # bozuk / yarim icerikli paket
                self.bad += 1
            if addr and addr != self.source:
                print(f"[rtcm] duzeltme kaynagi: {addr[0]}:{addr[1]}", flush=True)
                self.source = addr
        if not frames:
            return
        ok = self.writer.write(b"".join(frames))
        with self._lock:
            if not ok:
                self.dropped += len(frames)
                return
            self.frames += len(frames)
            self._t_last = now
            n = sum(len(f) for f in frames)
            self._win.append((now, n))
            for f in frames:
                t = msg_type(f)
                self.types[t] = self.types.get(t, 0) + 1

    def latest(self):
        """Durum paketi icin ozet: age = son yazilan duzeltmeden beri sn, bps = son 5 sn ortalamasi."""
        now = time.monotonic()
        with self._lock:
            while self._win and now - self._win[0][0] > 5.0:
                self._win.popleft()
            return {"age": None if self._t_last is None else round(now - self._t_last, 1),
                    "bps": round(sum(n for _, n in self._win) / 5.0),
                    "frames": self.frames, "bad": self.bad, "dropped": self.dropped,
                    "types": {str(k): v for k, v in sorted(self.types.items(), key=lambda kv: kv[0] or 0)}}
