"""Tek noktaya git (go to). Donanimdan bagimsiz; tests/test_navigator.py ile test edilir.

GNSS konumundan hedefe kerteriz ve mesafe hesaplanir, kerteriz HeadingController'a hedef
yon olarak verilir. Yon farki buyukse once yerinde doner, sonra seyir gazi verir; hedefe
yaklasirken yavaslar, var-is yaricapina girince durur (motorlar notr).

Guvenlik: GNSS konumu ya da yonu yoksa durur (hedef korunur, veri gelince devam eder);
baslangictan max_range'den uzak hedef reddedilir; hedeften away_time boyunca uzaklasirsa
(tipik sebep: yanlis yon duzeltmesi) iptal eder; yon kontrolcusu hata verirse iptal eder.
"""
import math

from heading import wrap180

EARTH_R = 6371000.0


def bearing_distance(lat1, lon1, lat2, lon2):
    """(kerteriz deg, kuzeyden saat yonunde 0..360; mesafe m). Birkac km'ye kadar yerel duzlem yeterli."""
    dn = math.radians(lat2 - lat1) * EARTH_R
    de = math.radians(lon2 - lon1) * EARTH_R * math.cos(math.radians((lat1 + lat2) / 2))
    return math.degrees(math.atan2(de, dn)) % 360.0, math.hypot(dn, de)


class Navigator:
    def __init__(self, arrive_radius=2.0, slow_radius=10.0, min_slow_frac=0.5, turn_in_place_deg=45.0,
                 max_range=300.0, away_margin=3.0, away_time=10.0):
        self.arrive_radius, self.slow_radius, self.min_slow_frac = arrive_radius, slow_radius, min_slow_frac
        self.turn_in_place_deg, self.max_range = turn_in_place_deg, max_range
        self.away_margin, self.away_time = away_margin, away_time
        self.target = None
        self.target_id = None
        self.cruise = 0.0
        self.state = "bos"
        self.info = {"state": self.state}

    @property
    def active(self):
        return self.target is not None

    def start(self, target_id, lat, lon, pos, cruise):
        """pos: (lat, lon) ya da None. Hata varsa nedeni doner ve baslamaz."""
        self.target_id = target_id
        if pos is None:
            return self._stop("reddedildi: GNSS konumu yok")
        _, dist = bearing_distance(pos[0], pos[1], lat, lon)
        if dist > self.max_range:
            return self._stop(f"reddedildi: hedef {dist:.0f} m uzakta (sınır {self.max_range:.0f} m)")
        self.target, self.cruise = (lat, lon), max(0.0, min(1.0, cruise))
        self.best, self._away_t = dist, 0.0
        self._prev_dist, self._v_close, self._boost = None, 0.0, 0.0
        self.state = "gidiyor"
        return ""

    def cancel(self, reason):
        self._stop(reason)

    def _stop(self, reason):
        self.target = None
        self.state = reason
        self.info = {"state": reason, "id": self.target_id}
        return reason

    def step(self, pos, heading, rate, dt, hc):
        """pos (lat, lon)|None, heading: burun yonu (kuzeyden saat yonu)|None, rate: saat yonu deg/s|None.
        -> (gaz 0..1, donus -1..1)."""
        if not self.active:
            return 0.0, 0.0
        if pos is None or heading is None or rate is None:
            hc.reset()
            missing = "GNSS konumu" if pos is None else "yön" if heading is None else "dönüş hızı (IMU)"
            self.state = f"bekliyor: {missing} yok"
            self.info = {"state": self.state, "id": self.target_id}
            return 0.0, 0.0

        bearing, dist = bearing_distance(pos[0], pos[1], *self.target)
        if dist <= self.arrive_radius:
            hc.reset()
            self._stop("vardı")
            self.info["dist"] = round(dist, 1)
            return 0.0, 0.0

        if dist < self.best - 0.5:
            self.best, self._away_t = dist, 0.0
        elif dist > self.best + self.away_margin:
            self._away_t += dt
        if self._away_t > self.away_time:
            hc.reset()
            self._stop("iptal: hedeften uzaklaşıyor (yön düzeltmesi yanlış olabilir)")
            return 0.0, 0.0

        turn, _ = hc.step_to(bearing, heading, rate, dt)
        cap = min(1.0, self.cruise + 0.2)  # otomatikte tam guc donus yok; seyir gazina gore sinirli
        turn = max(-cap, min(cap, turn))
        if hc.fault:
            self._stop(f"iptal: {hc.fault}")
            return 0.0, 0.0

        err = wrap180(bearing - heading)
        if abs(err) > self.turn_in_place_deg:
            thr = 0.0  # once don
        else:
            # hedefe yaklasirken yavasla; ama akinti yuzunden yaklasamiyorsa (kapanma hizi dusuk)
            # gazi yavas yavas seyir gazina kadar geri ac
            if self._prev_dist is not None and dt > 0:
                v = (self._prev_dist - dist) / dt
                self._v_close += (v - self._v_close) * min(1.0, dt / 1.0)  # ~1 sn yumusatma
            self._boost += (0.3 if self._v_close < 0.15 else -0.3) * dt
            self._boost = max(0.0, min(1.0, self._boost))
            slow = min(1.0, max(self.min_slow_frac, min(1.0, dist / self.slow_radius)) + self._boost)
            thr = self.cruise * math.cos(math.radians(err)) * slow
        self._prev_dist = dist
        self.state = "gidiyor"
        self.info = {"state": self.state, "id": self.target_id, "dist": round(dist, 1),
                     "bearing": round(bearing, 1), "heading": round(heading, 1), "err": round(err, 1),
                     "thr": round(thr, 2)}
        return thr, turn
