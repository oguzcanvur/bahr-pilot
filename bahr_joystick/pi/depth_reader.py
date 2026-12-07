"""Garmin echoMAP NMEA okuyucu (derinlik + su sicakligi), arka plan is parcacigi.

echoMAP USB-seri (FTDI) uzerinden 38400 baud NMEA 0183 yollar. Derinlik icin
$SDDPT (transduserden derinlik + ofset, metre) tercih edilir, yoksa $SDDBT'nin
metre alani kullanilir. Dip bulunamazsa bu cumleler bos gelir; o zaman derinlik
yok sayilir. Su sicakligi $SDMTW'den gelir. Kablo cikarilirsa yeniden baglanir.
"""
import threading
import time

DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_usb_serial_converter_FTCSEIES-if00-port0"


def nmea_ok(line):
    """$...*HH cumlesinin saglama toplami dogru mu?"""
    if not line.startswith("$") or "*" not in line:
        return False
    body, _, cs = line[1:].partition("*")
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(cs[:2], 16)
    except ValueError:
        return False


def _float(s):
    try:
        return float(s)
    except ValueError:
        return None


def parse(line):
    """NMEA satirindan {'depth': m} veya {'temp': C} cikarir; ilgisizse {}."""
    if not nmea_ok(line):
        return {}
    f = line[1:line.index("*")].split(",")
    kind = f[0][2:]
    if kind == "DPT" and len(f) >= 2:
        depth, offset = _float(f[1]), _float(f[2]) if len(f) > 2 else None
        if depth is not None:
            return {"depth": depth + (offset or 0.0), "src": "DPT"}
    elif kind == "DBT" and len(f) >= 5:
        depth = _float(f[3])  # metre alani
        if depth is not None:
            return {"depth": depth, "src": "DBT"}
    elif kind == "MTW" and len(f) >= 2:
        temp = _float(f[1])
        if temp is not None:
            return {"temp": temp}
    return {}


class DepthReader:
    def __init__(self, port=DEFAULT_PORT, baud=38400):
        self.port, self.baud = port, baud
        self._lock = threading.Lock()
        self._depth = self._temp = None
        self._src = ""
        self._t_depth = self._t_temp = self._t_rx = -1e9
        self.errors = 0
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        import serial
        while True:
            try:
                with serial.Serial(self.port, self.baud, timeout=1.0) as s:
                    print(f"[echomap] {self.port} acildi", flush=True)
                    while True:
                        line = s.readline().decode("ascii", "replace").strip()
                        if not line:
                            continue
                        now = time.monotonic()
                        got = parse(line)
                        with self._lock:
                            self._t_rx = now
                            if "depth" in got:
                                self._depth, self._src, self._t_depth = got["depth"], got["src"], now
                            if "temp" in got:
                                self._temp, self._t_temp = got["temp"], now
            except Exception as e:  # kablo cikti, port yok vb.
                self.errors += 1
                print(f"[echomap] hata: {type(e).__name__}: {e}", flush=True)
                time.sleep(2.0)

    def latest(self):
        now = time.monotonic()
        with self._lock:
            return {
                "depth": self._depth if now - self._t_depth < 3.0 else None,
                "depth_age": round(now - self._t_depth, 1) if self._depth is not None else None,
                "src": self._src,
                "temp": self._temp if now - self._t_temp < 5.0 else None,
                "link": now - self._t_rx < 3.0,
                "errors": self.errors,
            }
