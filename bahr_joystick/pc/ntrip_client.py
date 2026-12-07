"""NTRIP istemcisi (PC tarafi): caster'dan RTCM3 duzeltmesi ceker, tam cercevelere boler
ve UDP ile Pi'ye iletir. Pi bunlari GNSS'in seri portuna yazar (pi/rtcm_rx.py).

Protokol mantigi bahr-gcs/gcs/ntrip_client.py'den (TUSAGA-Aktif'e karsi denenmis)
alindi; Qt yerine duz is parcacigi, ustune NTRIP v2 (HTTP/1.1, chunked) eklendi.

  caster --TCP--> NtripClient --(Rtcm3Framer)--> RtcmForwarder --UDP 5006--> Pi

Kullanici adi / sifre yalnizca bellekte tutulur; hata mesajlarina, kayitlara yazilmaz.
VRS mount point'leri (or. TUSAGA VRSRTCM31) en yakin sanal istasyonu secmek icin
saniyede bir GGA ister; GGA teknenin GNSS konumundan uretilir (set_position).
"""
import base64
import os
import re
import socket
import sys
import threading
import time
from collections import Counter, deque
from datetime import datetime, timezone

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pi"))
from rtcm3 import Rtcm3Framer, msg_type, pack_datagrams  # noqa: E402

RTCM_UDP_PORT = 5006
GGA_INTERVAL_S = 1.0
RECONNECT_S = 5.0
CONNECT_TIMEOUT_S = 10.0
STALL_S = 30.0  # bu kadar veri gelmezse baglanti yenilenir (caster takilmasi)

_OK = re.compile(rb"^(ICY 200 OK|HTTP/1\.[01] 200)", re.IGNORECASE)


def _nmea_coord(value, is_lat):
    hemi = ("N" if value >= 0 else "S") if is_lat else ("E" if value >= 0 else "W")
    value = abs(value)
    deg = int(value)
    minutes = (value - deg) * 60.0
    if round(minutes, 4) >= 60.0:
        deg, minutes = deg + 1, 0.0
    return f"{deg:0{2 if is_lat else 3}d}{minutes:07.4f}", hemi


def build_gga(lat, lon, hgt=0.0, sats=8, now=None):
    """VRS'nin yaklasik konumu bilmesi icin GGA. Kalite 1: bir cozum iddiasi degil, ipucu."""
    now = now or datetime.now(timezone.utc)
    t = now.strftime("%H%M%S") + f".{now.microsecond // 10000:02d}"
    la, lah = _nmea_coord(lat, True)
    lo, loh = _nmea_coord(lon, False)
    body = f"GPGGA,{t},{la},{lah},{lo},{loh},1,{max(4, min(int(sats), 12)):02d},1.0,{hgt:.1f},M,0.0,M,,"
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}\r\n"


class Dechunker:
    """HTTP/1.1 'Transfer-Encoding: chunked' govdesini acar (NTRIP v2 caster'lari kullanir)."""

    def __init__(self):
        self._buf = bytearray()
        self._left = 0       # mevcut parcada kalan veri
        self._crlf = False   # parca verisinden sonraki CRLF bekleniyor

    def feed(self, data):
        self._buf += data
        out = bytearray()
        b = self._buf
        while b:
            if self._left:
                n = min(self._left, len(b))
                out += b[:n]
                del b[:n]
                self._left -= n
                if not self._left:
                    self._crlf = True
                continue
            if self._crlf:
                if len(b) < 2:
                    break
                del b[:2]
                self._crlf = False
                continue
            i = b.find(b"\r\n")
            if i < 0:
                if len(b) > 64:
                    raise OSError("chunked: gecersiz parca basligi")
                break
            try:
                size = int(bytes(b[:i]).split(b";")[0].strip() or b"0", 16)
            except ValueError:
                raise OSError("chunked: gecersiz parca boyu")
            del b[:i + 2]
            if size == 0:
                raise OSError("Sunucu akisi bitirdi")
            self._left = size
        return bytes(out)


def build_request(host, mountpoint, user, password, version):
    auth = base64.b64encode(f"{user}:{password}".encode()).decode()
    if version == 2:
        lines = [f"GET /{mountpoint} HTTP/1.1", f"Host: {host}", "Ntrip-Version: Ntrip/2.0",
                 "User-Agent: NTRIP BAHR-GCS/1.0", "Connection: close"]
    else:
        lines = [f"GET /{mountpoint} HTTP/1.0", f"Host: {host}", "Ntrip-Version: Ntrip/1.0",
                 "User-Agent: NTRIP BAHR-GCS/1.0"]
    if user or password:
        lines.append(f"Authorization: Basic {auth}")
    return ("\r\n".join(lines) + "\r\n\r\n").encode("ascii")


def explain_refusal(header):
    """Caster cevabinin ilk satiri -> anlasilir Turkce aciklama (kimlik bilgisi icermez)."""
    first = header.split(b"\r\n", 1)[0].decode("ascii", "replace").strip()
    if first.upper().startswith("SOURCETABLE"):
        return "mount point bulunamadı (caster kaynak tablosu döndürdü)"
    if " 401" in first:
        return "kullanıcı adı / şifre reddedildi (401)"
    if " 404" in first:
        return "mount point bulunamadı (404)"
    return f"caster reddetti: {first[:80]}"


class RtcmForwarder:
    """Tam RTCM3 cercevelerini UDP ile Pi'ye yollar (her paket yalnizca tam cerceveler icerir)."""

    def __init__(self, host, port=RTCM_UDP_PORT):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sent_bytes = 0
        self.errors = 0

    def send(self, frames):
        for dg in pack_datagrams(frames):
            try:
                self.sock.sendto(dg, self.addr)
                self.sent_bytes += len(dg)
            except OSError:
                self.errors += 1

    def close(self):
        self.sock.close()


class NtripClient:
    """Arka plan is parcacigi; on_frames(list[bytes]) bu is parcacigindan cagrilir."""

    def __init__(self, host, port, mountpoint, user, password, on_frames, version=1):
        self.host, self.port, self.mountpoint = host, int(port), mountpoint.strip().lstrip("/")
        self._user, self._password = user, password
        self.version = 2 if int(version) == 2 else 1
        self.on_frames = on_frames
        self._gga = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = None
        self.state = "kapalı"      # kapalı / bağlanıyor / bağlı / hata
        self.error = ""
        self.bytes_total = 0
        self.frames_total = 0
        self.types = Counter()
        self.last_frame = None     # time.monotonic()
        self._rx = deque()         # (t, bayt) son 5 sn
        self.gga_sent = 0

    def __repr__(self):  # sifre asla gorunmesin
        return f"NtripClient({self.host}:{self.port}/{self.mountpoint}, v{self.version})"

    def set_position(self, lat, lon, hgt=0.0, sats=8):
        """Teknenin son konumu (GGA icin). Ana is parcacigindan cagrilabilir."""
        if lat is None or lon is None or (lat == 0.0 and lon == 0.0):
            return
        self._gga = (lat, lon, hgt or 0.0, sats or 8)

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True, name="ntrip")
        self._thread.start()

    def stop(self, wait=2.0):
        self._stop.set()
        if self._thread:
            self._thread.join(wait)
        self.state = "kapalı"

    def stats(self):
        now = time.monotonic()
        with self._lock:
            while self._rx and now - self._rx[0][0] > 5.0:
                self._rx.popleft()
            bps = sum(n for _, n in self._rx) / 5.0
        return {"state": self.state, "error": self.error, "bytes": self.bytes_total, "bps": bps,
                "frames": self.frames_total, "age": None if self.last_frame is None else now - self.last_frame,
                "types": dict(self.types), "gga": self._gga is not None, "gga_sent": self.gga_sent}

    # --- is parcacigi ---
    def _run(self):
        while not self._stop.is_set():
            self.state, self.error = "bağlanıyor", ""
            try:
                self._session()
            except OSError as e:
                self.error = str(e) or type(e).__name__
            except Exception as e:  # beklenmeyen: is parcacigi olmesin, tekrar denesin
                self.error = f"{type(e).__name__}: {e}"
            if self._stop.is_set():
                break
            self.state = "hata"
            self._stop.wait(RECONNECT_S)

    def _session(self):
        framer = Rtcm3Framer()
        with socket.create_connection((self.host, self.port), timeout=CONNECT_TIMEOUT_S) as s:
            s.sendall(build_request(self.host, self.mountpoint, self._user, self._password, self.version))
            head = b""
            while b"\r\n\r\n" not in head:
                chunk = s.recv(1024)
                if not chunk:
                    raise OSError(explain_refusal(head) if head else "caster bağlantıyı kapattı")
                head += chunk
                if len(head) > 16384:
                    raise OSError("caster'dan çok uzun başlık geldi")
            header, _, rest = head.partition(b"\r\n\r\n")
            if not _OK.search(header):
                raise OSError(explain_refusal(header))
            chunked = b"transfer-encoding: chunked" in header.lower()
            dechunk = Dechunker() if chunked else None
            self.state, self.error = "bağlı", ""
            s.settimeout(0.5)
            last_gga = 0.0
            last_data = time.monotonic()
            data = rest
            while not self._stop.is_set():
                if data:
                    if dechunk:
                        data = dechunk.feed(data)
                    self._ingest(framer, data)
                    last_data = time.monotonic()
                now = time.monotonic()
                if self._gga and now - last_gga >= GGA_INTERVAL_S:
                    s.sendall(build_gga(*self._gga).encode("ascii"))
                    self.gga_sent += 1
                    last_gga = now
                if now - last_data > STALL_S:
                    raise OSError(f"{STALL_S:.0f} sn veri gelmedi, yeniden bağlanılıyor")
                try:
                    data = s.recv(4096)
                except socket.timeout:
                    data = b""
                    continue
                if not data:
                    raise OSError("caster bağlantıyı kapattı")

    def _ingest(self, framer, data):
        now = time.monotonic()
        with self._lock:
            self._rx.append((now, len(data)))
        self.bytes_total += len(data)
        frames = framer.feed(data)
        if not frames:
            return
        self.frames_total += len(frames)
        self.last_frame = now
        for f in frames:
            self.types[msg_type(f)] += 1
        try:
            self.on_frames(frames)
        except Exception as e:  # iletim hatasi istemciyi dusurmesin
            self.error = f"iletim: {type(e).__name__}: {e}"
