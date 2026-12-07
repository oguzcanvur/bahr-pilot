"""Pi'nin sistem saatini GNSS saatine esitler.

Pi'de pil destekli saat (RTC) yok ve sahada internet yok; acilista saat son kapanistaki
degerden baslar (gunlerce geride kalabilir). GNSS alicisi dogru UTC verir. Fark `threshold_s`'den
buyukse `sudo -n date -u -s @<zaman>` ile saat ayarlanir; sonra `recheck_s`'de bir yeniden bakilir.

Kontrol dongusu yalnizca time.monotonic kullanir; saatin atlamasi motor zamanlamasini etkilemez.
Komut ayri bir is parcaciginda calisir, ana donguyu bekletmez.
"""
import subprocess
import threading
import time

MIN_VALID_UNIX = 1.7e9  # 2023'ten once: alici saati henuz bilmiyor, kullanma


def set_clock_sudo(t):
    r = subprocess.run(["sudo", "-n", "date", "-u", "-s", f"@{t:.3f}"], capture_output=True, text=True, timeout=10)
    if r.returncode != 0:
        raise RuntimeError((r.stderr or r.stdout).strip() or f"date cikis kodu {r.returncode}")


class ClockSync:
    def __init__(self, threshold_s=2.0, recheck_s=600.0, setter=set_clock_sudo, clock=time.time,
                 log=lambda m: print(m, flush=True)):
        self.threshold_s, self.recheck_s = threshold_s, recheck_s
        self.setter, self.clock, self.log = setter, clock, log
        self._next = 0.0
        self._busy = False
        self.state = "bekliyor"   # bekliyor / dogru / ayarlandi / hata

    def due(self, now_mono):
        """Bakma zamani geldi mi (gelmediyse GNSS'i okumaya gerek yok)."""
        return not self._busy and now_mono >= self._next

    def maybe_sync(self, g, now_mono):
        """g: GnssReader.latest(). Her dongude cagrilabilir; cogu zaman hemen doner."""
        if self._busy or now_mono < self._next or not g or not g.get("link"):
            return
        p = g.get("pos") or {}
        t = p.get("gps_unix")
        if t is None or t < MIN_VALID_UNIX or p.get("type", "NONE") == "NONE":
            return
        target = t + (p.get("age") or 0.0)
        err = self.clock() - target
        self._next = now_mono + self.recheck_s
        if abs(err) < self.threshold_s:
            self.state = "dogru"
            return
        self._busy = True
        threading.Thread(target=self._apply, args=(target, err), daemon=True).start()

    def _apply(self, target, err):
        try:
            self.setter(target)
            self.state = "ayarlandi"
            self.log(f"[saat] GNSS'e gore ayarlandi (fark {err:+.1f} s)")
        except Exception as e:  # saat ayarlanamasa da kontrol surmeli
            self.state = "hata"
            self.log(f"[saat] ayarlanamadi: {e}")
        finally:
            self._busy = False
