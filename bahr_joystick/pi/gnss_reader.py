"""Cift antenli GNSS okuyucu (Unicore/NovAtel ASCII), arka plan is parcacigi.

Modul USB-seri (CH340) uzerinden 115200 baud yollar:
  #BESTPOSA  (5 Hz)  konum, yukseklik, dogruluk, uydu sayisi
  #HEADINGA  (1 Hz)  iki anten arasindan yon, pitch, baz uzunlugu
Satirlarin sonundaki 8 haneli CRC32 dogrulanir; tutmayan satir atilir.
Konum Garmin echoMAP'ten DEGIL, bu modulden gelir.

RTK duzeltmeleri (RTCM3) ayni seri porta write() ile yazilir: port bir kez acilir,
okuma bu is parcaciginda, yazma rtcm_rx.py'nin is parcaciginda yapilir. Bu yuzden
bahr-boat calisirken ayni porta yazan baska bir surec (or. bahr-gcs'nin
tools/rtcm_relay.py'si) ACILMAMALI.
"""
import threading
import time

DEFAULT_PORT = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"


def _crc_table():
    table = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ 0xEDB88320 if c & 1 else c >> 1
        table.append(c)
    return table


_TABLE = _crc_table()


def novatel_crc(text):
    """NovAtel/Unicore ASCII CRC32: '#' ile '*' arasi; baslangic 0, son XOR yok."""
    crc = 0
    for ch in text.encode("ascii"):
        crc = _TABLE[(crc ^ ch) & 0xFF] ^ (crc >> 8)
    return crc


def crc_ok(line):
    if not line.startswith("#") or "*" not in line:
        return False
    body, _, cs = line[1:].partition("*")
    try:
        return novatel_crc(body) == int(cs[:8], 16)
    except ValueError:
        return False


def _num(s):
    try:
        return float(s)
    except ValueError:
        return None


GPS_EPOCH_UNIX = 315964800  # 1980-01-06
GPS_UTC_LEAP_S = 18         # 2017'den beri; Pi'de RTC yok, internetsiz saat yanlis -> zaman GNSS'ten


def gps_unix(header):
    """Basliktaki GPS hafta/saniye -> UTC unix zamani; alici saati henuz bilmiyorsa None."""
    try:
        status, week, sec = header[4], int(header[5]), float(header[6])
    except (IndexError, ValueError):
        return None
    if status == "UNKNOWN" or week < 2000:
        return None
    return round(GPS_EPOCH_UNIX + week * 604800 + sec - GPS_UTC_LEAP_S, 2)


def parse(line):
    """BESTPOSA / HEADINGA satirindan sozluk; ilgisiz ya da bozuksa {}."""
    if not crc_ok(line):
        return {}
    header, _, data = line[1:line.index("*")].partition(";")
    h = header.split(",")
    name = h[0]
    f = data.split(",")
    if name == "BESTPOSA" and len(f) >= 15:
        return {"msg": "pos", "gps_unix": gps_unix(h), "sol": f[0], "type": f[1], "lat": _num(f[2]), "lon": _num(f[3]),
                "hgt": _num(f[4]), "lat_std": _num(f[7]), "lon_std": _num(f[8]), "hgt_std": _num(f[9]),
                "diff_age": _num(f[11]),  # alicinin kullandigi duzeltmenin yasi (sn); duzeltme yoksa 0
                "sats_tracked": int(f[13]), "sats_used": int(f[14])}
    if name == "HEADINGA" and len(f) >= 11:
        return {"msg": "hdg", "sol": f[0], "type": f[1], "baseline": _num(f[2]), "heading": _num(f[3]),
                "pitch": _num(f[4]), "hdg_std": _num(f[6]), "sats_used": int(f[10])}
    return {}


class GnssReader:
    def __init__(self, port=DEFAULT_PORT, baud=115200):
        self.port, self.baud = port, baud
        self._lock = threading.Lock()
        self._pos = self._hdg = None
        self._t_pos = self._t_hdg = self._t_rx = -1e9
        self.errors = 0
        self._ser = None                    # acik seri port (RTCM yazmak icin paylasilir)
        self._wlock = threading.Lock()
        self.written = 0                    # GNSS'e yazilan RTCM bayti
        self.write_errors = 0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        import serial
        while True:
            try:
                with serial.Serial(self.port, self.baud, timeout=1.0, write_timeout=0.5) as s:
                    print(f"[gnss] {self.port} acildi", flush=True)
                    self._ser = s
                    while True:
                        line = s.readline().decode("ascii", "replace").strip()
                        if not line:
                            continue
                        now = time.monotonic()
                        got = parse(line)
                        with self._lock:
                            self._t_rx = now
                            if got.get("msg") == "pos":
                                self._pos, self._t_pos = got, now
                            elif got.get("msg") == "hdg":
                                self._hdg, self._t_hdg = got, now
            except Exception as e:  # kablo cikti, port yok vb.
                self._ser = None
                self.errors += 1
                print(f"[gnss] hata: {type(e).__name__}: {e}", flush=True)
                time.sleep(2.0)

    def write(self, data):
        """RTCM baytlarini okuyucunun actigi ayni porta yazar; port kapaliysa False."""
        s = self._ser
        if s is None:
            return False
        try:
            with self._wlock:
                s.write(data)
            self.written += len(data)
            return True
        except Exception:  # SerialTimeoutException, OSError: okuma tarafi yeniden acar
            self.write_errors += 1
            return False

    def latest(self):
        now = time.monotonic()
        with self._lock:
            pos = self._pos if now - self._t_pos < 2.0 else None
            hdg = self._hdg if now - self._t_hdg < 3.0 else None
            out = {"link": now - self._t_rx < 3.0, "errors": self.errors, "pos": None, "hdg": None}
            if pos:
                out["pos"] = {k: pos[k] for k in ("sol", "type", "lat", "lon", "hgt", "lat_std", "lon_std",
                                                  "sats_tracked", "sats_used", "gps_unix", "diff_age")}
                out["pos"]["age"] = round(now - self._t_pos, 3)  # saat esitlemesi icin: paket ne kadar once geldi
            if hdg:
                out["hdg"] = {k: hdg[k] for k in ("sol", "type", "heading", "pitch", "baseline", "hdg_std",
                                                  "sats_used")}
                out["hdg"]["age"] = round(now - self._t_hdg, 3)  # yon fuzyonu: yeni olcumu tanimak icin
            return out
