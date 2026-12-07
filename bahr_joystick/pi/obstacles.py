"""Engel bolgeleri (samandira, fiskiye...): arayuzde teknenin konumuyla isaretlenir, Pi'ye gonderilir.

Plan, bolgelerin dis halkasina (r + GNSS payi) hic girmeyecek sekilde PC'de uretilir. Pi'deki bu kontrol
son emniyet: tekne gorev ya da Buraya git sirasinda bir engelin IC halkasina (kullanicinin sectigi r) girerse
gaz kesilir (akinti, ruzgar ya da GNSS hatasi tekneyi plandan saptirmis olabilir).

Donanimdan bagimsiz; tests/test_obstacles.py ile test edilir.
"""
import math

EARTH_R = 6371000.0
MAX_OBSTACLES = 500


def dist_m(a, b):
    k = math.cos(math.radians((a[0] + b[0]) / 2))
    return math.hypot(math.radians(b[1] - a[1]) * EARTH_R * k, math.radians(b[0] - a[0]) * EARTH_R)


class Obstacles:
    def __init__(self):
        self.id = None
        self.items = []   # [(lat, lon, r_ic, r_dis)]

    def load(self, msg):
        """{"type": "obstacles_def", "id": "...", "obs": [[lat, lon, r, pay], ...]} -> True/False (gecersiz)."""
        try:
            oid = str(msg["id"])[:64]
            items = []
            for o in msg["obs"][:MAX_OBSTACLES]:
                lat, lon, r, pay = (float(v) for v in o[:4])
                if not (-90 <= lat <= 90 and -180 <= lon <= 180 and 0 < r <= 50 and 0 <= pay <= 20):
                    raise ValueError("gecersiz engel")
                items.append((lat, lon, r, r + pay))
        except (KeyError, TypeError, ValueError):
            return False
        self.id, self.items = oid, items
        return True

    def hit(self, pos):
        """Teknenin konumu bir engelin ic halkasinda mi -> (engel no 1.., uzaklik m) ya da None."""
        if pos is None:
            return None
        for i, (lat, lon, r, _) in enumerate(self.items):
            d = dist_m(pos, (lat, lon))
            if d < r:
                return i + 1, d
        return None

    def info(self):
        return {"id": self.id, "n": len(self.items)}
