"""Batimetri gorevi: hatlari cizgiye kilitlenerek gez, hatlar uzerinde olcum kaydet.

Donanimdan bagimsiz; tests/test_mission.py ile test edilir.

Hat takibi: gorus hatti (line-of-sight) yonlendirmesi. Tekne hattin uzerinde, bulundugu
noktanin `lookahead_m` ilerisindeki noktaya yonelir; hattan yana kaydikca hedef yon hatta
dogru kirilir ve tekne cizgiye geri doner. Hedef yon HeadingController.step_to'ya verilir.

Gorev, sirayla gezilen bolumlerden olusur: gecis (olcum yok) -> hat 1 (olcum) -> gecis ->
hat 2 ... Duraklatilip devam ettirilince ayni bolumden surer; gecis bolumu teknenin o anki
yerinden yeniden baslar. Guvenlik: GNSS konumu/yonu ya da IMU donus hizi yoksa gaz kesilir;
hattan `max_xtrack_m`'den fazla uzaklasilirsa ya da `stall_s` boyunca ilerlenemezse gorev
durur (tipik sebep: yanlis yon duzeltmesi ya da guclu akinti).
"""
import csv
import math
import os
import time

from heading import wrap180

EARTH_R = 6371000.0


def local_xy(origin, p):
    """origin'e gore (dogu, kuzey) metre."""
    k = math.cos(math.radians(origin[0]))
    return (math.radians(p[1] - origin[1]) * EARTH_R * k, math.radians(p[0] - origin[0]) * EARTH_R)


class LineGuide:
    """A'dan B'ye cizgi takibi icin geometri."""

    def __init__(self, a, b, lookahead_m):
        self.a, self.b, self.lookahead = a, b, lookahead_m
        bx, by = local_xy(a, b)
        self.length = math.hypot(bx, by)
        self.ux, self.uy = (bx / self.length, by / self.length) if self.length > 0 else (0.0, 1.0)
        self.bearing = math.degrees(math.atan2(self.ux, self.uy)) % 360.0
        self.integ = 0.0

    def where(self, pos, dt=0.0, ki=0.0):
        """-> (hat boyunca ilerleme m, hattin solunda kalma m (+ sol), istenen yon).
        dt/ki verilirse integral LOS: surekli yan akintida kalan sapmayi zamanla kapatir."""
        px, py = local_xy(self.a, pos)
        along = px * self.ux + py * self.uy
        left = px * -self.uy + py * self.ux
        if dt:
            # Borhaug tipi integral: sapma buyukken yavas birikir (sarmaya karsi), sinirli
            self.integ += dt * left * self.lookahead / (self.lookahead ** 2 + (left + ki * self.integ) ** 2)
            self.integ = max(-3 * self.lookahead / max(ki, 1e-6), min(3 * self.lookahead / max(ki, 1e-6),
                                                                       self.integ))
        want = (self.bearing + math.degrees(math.atan2(left + ki * self.integ, self.lookahead))) % 360.0
        return along, left, want


class Mission:
    def __init__(self, lookahead_m=6.0, ki=0.6, turn_in_place_deg=50.0, end_tol_m=1.0,
                 max_xtrack_m=25.0, stall_s=40.0, settle_deg=15.0, settle_m=1.0,
                 turn_lookahead_m=2.5, turn_speed_ratio=0.6):
        self.lookahead_m, self.turn_in_place_deg, self.end_tol_m = lookahead_m, turn_in_place_deg, end_tol_m
        # olcumsuz parcalar (U donusu yayi, engel dolanma): kisa parcalar; uzak bakis noktasi yayin disina
        # tasirdi -> yakin bak, yavas git (bahr-gcs de donuslerde hizi dusuruyor: TURN_SPEED_RATIO)
        self.turn_lookahead_m, self.turn_speed_ratio = turn_lookahead_m, turn_speed_ratio
        # olcum kaydi, tekne hatta oturunca baslar: burun hat yonune settle_deg'den yakin ve hattan
        # settle_m'den az sapma. 2026-11-05 sahada her hattin ilk 2-3 olcumu tekne donerken alinmisti.
        self.settle_deg, self.settle_m = settle_deg, settle_m
        self._settled = False
        self.ki = ki
        self.max_xtrack_m, self.stall_s = max_xtrack_m, stall_s
        self.id = None
        self.lines = []
        self.state = "yok"
        self.fault = ""
        self.seg = 0
        self.guide = None
        self._from, self.from_id = None, None

    # --- gorev tanimi ---
    def load(self, mission_id, lines, sample_m, cruise, rec=None, lanes=None):
        """lines: [[(lat,lon),(lat,lon)], ...] gezilecek sirayla.
        rec: her parca icin olcum yapilsin mi (engel dolanma parcalari False; verilmezse hepsi True).
        lanes: her parcanin ait oldugu tarama hatti no'su (ilerleme ve olcum kaydi icin; verilmezse 1..N)."""
        self.id, self.lines = mission_id, [(tuple(p), tuple(q)) for p, q in lines]
        n = len(self.lines)
        self.rec = [bool(r) for r in rec] if rec is not None and len(rec) == n else [True] * n
        self.lanes = [int(x) for x in lanes] if lanes is not None and len(lanes) == n else list(range(1, n + 1))
        # olcumsuz parca turu: onceki olcum parcasindan farkli hatta aitse U donusu (planlayici donusu
        # sonraki hatta yazar), ayni hattaysa engel dolanma. Yalniz durum metni icin.
        self.turn_seg, last = [False] * n, None
        for i in range(n):
            if self.rec[i]:
                last = self.lanes[i]
            else:
                self.turn_seg[i] = last is not None and self.lanes[i] != last
        self.sample_m, self.cruise = sample_m, max(0.0, min(1.0, cruise))
        self.seg = 0          # cift = gecis (hattin basina), tek = hat; seg//2 = hat no
        self.guide = None
        self._from = None      # (parca, nokta): jump() ile secilen devam noktasi; o parca bu noktadan baslar
        self.from_id = None
        self.state = "yüklendi"
        self.fault = ""
        return self

    @property
    def done(self):
        return self.id is not None and self.seg >= 2 * len(self.lines)

    @property
    def on_survey_line(self):
        """Olcum kaydedilmeli mi: olcum hattinda ve hatta oturmus."""
        return (self.guide is not None and self.seg % 2 == 1 and self._settled
                and self.rec[self.seg // 2])

    @property
    def lane_no(self):
        """Su anki parcanin tarama hatti no'su (olcum kaydinda 'line')."""
        return self.lanes[min(self.seg // 2, len(self.lanes) - 1)] if self.lines else 0

    def pause(self, why="duraklatıldı"):
        if self.id is not None and not self.done:
            self.state = why
        self.guide = None      # devamda bolum yeniden kurulur (gecis o anki yerden baslar)

    def jump(self, k, along_m, jump_id=None):
        """Duraklatilmis gorevi k. parcanin (0..) basindan along_m ilerideki noktadan surdur: tekne once
        oraya gider (gecis), sonra parcanin kalanini izler. 2026-12-06: tekne samandira halatina takilip
        elle kurtarildiktan sonra kaldigi yerden degil, operatorun haritada sectigi yerden devam etsin.
        Tamamlanmis gorevde de calisir (atlanan bir yeri sonradan tarama). -> hata metni ya da ''."""
        if self.id is None:
            return "görev yok"
        if not 0 <= k < len(self.lines):
            return f"geçersiz parça {k + 1}"
        a, b = self.lines[k]
        dx, dy = local_xy(a, b)
        length = math.hypot(dx, dy)
        t = 0.0 if length < 1e-6 else max(0.0, min(1.0, float(along_m) / length))
        self._from = (k, (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
        self.seg, self.guide, self.fault = 2 * k, None, ""
        self.from_id = jump_id
        self.state = f"devam noktası: parça {k + 1}, {t * length:.0f} m ileride"
        return ""

    def info(self):
        i = min(self.seg // 2, len(self.lines) - 1) if self.lines else 0
        return {"id": self.id, "state": self.state, "fault": self.fault, "line": min(self.seg // 2 + 1,
                len(self.lines)), "lines": len(self.lines), "on_line": self.on_survey_line,
                "kind": "line" if self.seg % 2 else "transit", "rec": bool(self.lines) and self.rec[i],
                "lane": self.lane_no, "lane_total": max(self.lanes) if self.lines else 0,
                "from_id": getattr(self, "from_id", None)}

    def _start_segment(self, pos):
        line = self.lines[self.seg // 2]
        la = self.lookahead_m if self.rec[self.seg // 2] else self.turn_lookahead_m
        if self._from and self._from[0] != self.seg // 2:
            self._from = None  # secilen parca gecildi
        start = self._from[1] if self._from else line[0]
        if self.seg % 2 == 0:  # gecis: buradan hattin basina (ya da secilen devam noktasina)
            self.guide = LineGuide(pos, start, la)
        else:
            self.guide = LineGuide(start, line[1], la)
        self._best_along, self._stall_t = -1e9, 0.0
        self._settled = False

    def step(self, pos, heading, rate, dt, hc):
        """-> (gaz 0..1, donus -1..1). pos/heading/rate None ise gaz kesilir."""
        if self.id is None or self.fault or self.done:
            return 0.0, 0.0
        if pos is None or heading is None or rate is None:
            hc.reset()
            missing = "GNSS konumu" if pos is None else "yön" if heading is None else "dönüş hızı (IMU)"
            self.state = f"bekliyor: {missing} yok"
            return 0.0, 0.0
        if self.guide is None:
            self._start_segment(pos)
        rec_seg = self.seg % 2 == 1 and self.rec[self.seg // 2]
        along, left, want = self.guide.where(pos, dt, self.ki if rec_seg else 0.0)
        if along >= self.guide.length - self.end_tol_m:  # bolum bitti
            self.seg += 1
            self.guide = None
            hc.reset()
            if self.done:
                self.state = "tamamlandı"
                return 0.0, 0.0
            return self.step(pos, heading, rate, dt, hc)

        # guvenlik: hattan cok uzak ya da ilerleyemiyor
        if along > self._best_along + 0.3:
            self._best_along, self._stall_t = along, 0.0
        else:
            self._stall_t += dt
        if abs(left) > self.max_xtrack_m:
            return self._fail(f"hattan {abs(left):.0f} m uzaklaştı (yön düzeltmesi yanlış ya da akıntı çok güçlü)", hc)
        if self._stall_t > self.stall_s:
            return self._fail(f"{self.stall_s:.0f} sn ilerleyemedi (akıntı ya da engel)", hc)

        turn, _ = hc.step_to(want, heading, rate, dt)
        if hc.fault:
            return self._fail(hc.fault, hc)
        cap = min(1.0, self.cruise + 0.2)
        turn = max(-cap, min(cap, turn))
        err = wrap180(want - heading)
        if self.seg % 2 == 1 and not self._settled:  # bir kez oturunca hat sonuna kadar kayit surer
            # hat yonu degil istenen yon (err): yan akintida tekne yengec gibi acili gider, burun hatta
            # paralel olmaz ama hatti duzgun izler; hat yonuyle kiyaslasak hic kayit baslamazdi
            self._settled = abs(err) < self.settle_deg and abs(left) < self.settle_m and along >= 0.0
        cruise = self.cruise if self.rec[self.seg // 2] else self.cruise * self.turn_speed_ratio
        thr = 0.0 if abs(err) > self.turn_in_place_deg else cruise * math.cos(math.radians(err))
        total = max(self.lanes)
        if self.seg % 2 == 0:
            self.state = f"geçiş {self.lane_no}/{total}"
        elif rec_seg:
            self.state = f"hat {self.lane_no}/{total}"
        elif self.turn_seg[self.seg // 2]:
            self.state = f"dönüş → hat {self.lane_no}/{total}"
        else:
            self.state = f"engel dolanılıyor (hat {self.lane_no}/{total})"
        self.last = {"along": round(along, 1), "left": round(left, 2), "len": round(self.guide.length, 1),
                     "want": round(want, 1), "err": round(err, 1), "thr": round(thr, 2)}
        return thr, turn

    def _fail(self, why, hc):
        hc.reset()
        self.fault = why
        self.state = "durdu"
        self.guide = None
        return 0.0, 0.0


class SurveyLog:
    """Hat uzerindeyken her `sample_m` metrede bir olcum satiri (CSV, Pi'de kalici)."""

    FIELDS = ("n", "gnss_unix", "lat", "lon", "fix", "sats", "depth_m", "depth_corr_m", "roll", "pitch",
              "heading", "line", "pi_mono")

    def __init__(self, folder, mission_id, sample_m):
        os.makedirs(folder, exist_ok=True)
        self.path = os.path.join(folder, f"{mission_id}.csv")
        new = not os.path.exists(self.path)
        self.f = open(self.path, "a", newline="")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(self.FIELDS)
        self.sample_m = sample_m
        self.count = 0
        self.no_depth = 0
        self.recent = []
        self._last_pos = None

    def maybe_record(self, pos, depth, imu, heading, fix, line):
        """pos (lat,lon); depth: depth_reader.latest(); imu: imu_reader.latest() ya da None."""
        if self._last_pos is not None:
            x, y = local_xy(self._last_pos, pos)
            if math.hypot(x, y) < self.sample_m:
                return None
        if not depth or depth.get("depth") is None:
            self.no_depth += 1
            self._last_pos = pos  # derinlik yoksa bu noktayi atla, sonraki aralikta yeniden dene
            return None
        d = depth["depth"]
        roll = pitch = None
        dc = None
        if imu and imu.get("age", 1e9) < 0.5:
            roll, pitch = imu["roll"], imu["pitch"]
            dc = d * math.cos(math.radians(roll)) * math.cos(math.radians(pitch))
        self.count += 1
        row = (self.count, fix.get("gps_unix"), round(pos[0], 8), round(pos[1], 8), fix.get("type"),
               fix.get("sats_used"), round(d, 3), None if dc is None else round(dc, 3),
               None if roll is None else round(roll, 2), None if pitch is None else round(pitch, 2),
               None if heading is None else round(heading, 1), line, round(time.monotonic(), 2))
        self.w.writerow(row)
        self.f.flush()
        self._last_pos = pos
        pt = dict(zip(self.FIELDS, row))
        self.recent = (self.recent + [pt])[-5:]
        return pt

    def close(self):
        self.f.close()
