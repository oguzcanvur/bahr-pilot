import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from heading import HeadingController  # noqa: E402
from mission import Mission, SurveyLog, local_xy  # noqa: E402
from mixer import Ramp  # noqa: E402
from tests.test_navigator import DT, LAT0, LON0, Boat, offset  # noqa: E402

RECT_LINES = [[offset(LAT0, LON0, 10, 10), offset(LAT0, LON0, 10, 70)],
              [offset(LAT0, LON0, 15, 70), offset(LAT0, LON0, 15, 10)],
              [offset(LAT0, LON0, 20, 10), offset(LAT0, LON0, 20, 70)]]


def run(boat, mission, seconds, log=None, depth=4.0):
    hc, rl, rr = HeadingController(), Ramp(1.5, 0.3), Ramp(1.5, 0.3)
    t, max_left_on_line = 0.0, 0.0
    while t < seconds and not mission.done and not mission.fault:
        pos, hdg, rate = boat.sensors()
        thr, turn = mission.step(pos, hdg, rate, DT, hc)
        if mission.on_survey_line and mission.guide is not None:
            along, left, _ = mission.guide.where(pos)
            if along > 8:  # hatta oturduktan sonra
                max_left_on_line = max(max_left_on_line, abs(left))
            if log:
                log.maybe_record(pos, {"depth": depth}, None, hdg, {"type": "SIM", "sats_used": 0},
                                 mission.seg // 2 + 1)
        left_m = rl.step(max(-1, min(1, thr + turn)), DT, t)
        right_m = rr.step(max(-1, min(1, thr - turn)), DT, t)
        boat.step((left_m + right_m) / 2, (left_m - right_m) / 2)
        t += DT
    return t, max_left_on_line


class MissionTest(unittest.TestCase):
    def test_completes_three_lines_and_stays_on_line(self):
        m = Mission().load("m1", RECT_LINES, 1.0, 0.4)
        t, xt = run(Boat(heading=0), m, 900)
        self.assertTrue(m.done, m.state)
        self.assertEqual(m.state, "tamamlandı")
        self.assertLess(xt, 1.0)

    def test_cross_current_kept_near_line(self):
        m = Mission().load("m2", RECT_LINES, 1.0, 0.5)
        t, xt = run(Boat(heading=0, current=(0.25, 0.0)), m, 900)  # hatlara dik 0.25 m/s akinti
        self.assertTrue(m.done, m.state)
        self.assertLess(xt, 2.0)

    def test_wrong_heading_offset_stops(self):
        m = Mission().load("m3", RECT_LINES, 1.0, 0.4)
        t, _ = run(Boat(heading=0, heading_error=180), m, 300)
        self.assertNotEqual(m.fault, "")
        self.assertFalse(m.done)

    def test_pause_resume_keeps_line(self):
        m = Mission().load("m4", RECT_LINES, 1.0, 0.4)
        boat = Boat(heading=0)
        run(boat, m, 60)
        seg = m.seg
        m.pause()
        self.assertIsNone(m.guide)
        run(boat, m, 900)
        self.assertGreaterEqual(m.seg, seg)
        self.assertTrue(m.done, m.state)

    def test_unloaded_mission_is_safe(self):
        # 2026-11-04: info() yuklemeden once AttributeError atip kontrol servisini dusuruyordu
        m = Mission()
        self.assertEqual(m.info()["state"], "yok")
        self.assertFalse(m.done)
        self.assertFalse(m.on_survey_line)
        self.assertEqual(m.step((LAT0, LON0), 0.0, 0.0, DT, HeadingController()), (0.0, 0.0))
        m.pause()

    def test_missing_sensors_cut_throttle(self):
        m = Mission().load("m5", RECT_LINES, 1.0, 0.4)
        thr, turn = m.step(None, 0.0, 0.0, DT, HeadingController())
        self.assertEqual((thr, turn), (0.0, 0.0))
        self.assertIn("GNSS", m.state)

    def test_log_spacing_and_only_on_lines(self):
        with tempfile.TemporaryDirectory() as d:
            m = Mission().load("m6", RECT_LINES, 1.0, 0.4)
            log = SurveyLog(d, "m6", 1.0)
            run(Boat(heading=0), m, 900, log=log)
            log.close()
            rows = open(log.path).read().strip().splitlines()[1:]
            self.assertGreater(len(rows), 150)  # 3 hat x ~58 m / 1 m
            self.assertLess(len(rows), 200)
            pts = [tuple(map(float, r.split(",")[2:4])) for r in rows]
            gaps = [sum(v * v for v in local_xy(a, b)) ** 0.5 for a, b in zip(pts, pts[1:])]
            self.assertGreaterEqual(min(gaps), 0.99)

    def test_recording_starts_only_after_settling_on_line(self):
        # 2026-11-05 saha: her hattin ilk 2-3 olcumu tekne donerken alinmisti (burun ~80° farkli)
        for current in ((0.0, 0.0), (0.25, 0.0)):  # yan akintida da kayit baslamali
            m = Mission().load("m8", RECT_LINES, 1.0, 0.4)
            boat = Boat(heading=0, current=current)
            hc, rl, rr = HeadingController(), Ramp(1.5, 0.3), Ramp(1.5, 0.3)
            first = {}  # hat -> kayit basladigindaki (burun-hat yonu farki, hattan sapma)
            t = 0.0
            while t < 900 and not m.done and not m.fault:
                pos, hdg, rate = boat.sensors()
                thr, turn = m.step(pos, hdg, rate, DT, hc)
                if m.on_survey_line and m.seg // 2 not in first:
                    _, left, _ = m.guide.where(pos)
                    first[m.seg // 2] = (abs((hdg - m.guide.bearing + 180) % 360 - 180), abs(left))
                lm = rl.step(max(-1, min(1, thr + turn)), DT, t)
                rm = rr.step(max(-1, min(1, thr - turn)), DT, t)
                boat.step((lm + rm) / 2, (lm - rm) / 2)
                t += DT
            self.assertTrue(m.done, (current, m.state))
            self.assertEqual(sorted(first), [0, 1, 2], current)  # her hatta kayit basladi
            for ln, (dh, left) in first.items():
                self.assertLess(left, 1.0, (current, ln))
                if current == (0.0, 0.0):  # artik donerken (sahada 30-90°) kayit baslamiyor
                    self.assertLess(dh, 25.0, (current, ln))

    def test_obstacle_detour_no_recording_and_stays_clear(self):
        # hat (kuzey 10 m) bir engel yuzunden bolunmus: dogu 10->35 olc, engelin (dogu 45) kuzeyinden dolan
        # (olcum yok), 55->85 olc. Ic halka 2 m, dis (pay dahil) 4 m.
        cx = (10, 45)
        segs = [((10, 10), (10, 35), True), ((10, 35), (15.5, 39), False), ((15.5, 39), (15.5, 51), False),
                ((15.5, 51), (10, 55), False), ((10, 55), (10, 85), True)]
        lines = [[offset(LAT0, LON0, *a), offset(LAT0, LON0, *b)] for a, b, _ in segs]
        m = Mission().load("m9", lines, 1.0, 0.4, rec=[r for *_, r in segs], lanes=[1] * len(segs))
        with tempfile.TemporaryDirectory() as d:
            log = SurveyLog(d, "m9", 1.0)
            boat = Boat(heading=0)
            hc, rl, rr = HeadingController(), Ramp(1.5, 0.3), Ramp(1.5, 0.3)
            t, closest, states = 0.0, 1e9, set()
            while t < 600 and not m.done and not m.fault:
                pos, hdg, rate = boat.sensors()
                thr, turn = m.step(pos, hdg, rate, DT, hc)
                states.add(m.state.split(" (")[0].split(" ")[0])
                if m.on_survey_line:
                    log.maybe_record(pos, {"depth": 3.0}, None, hdg, {"type": "SIM"}, m.lane_no)
                n, e = local_xy((LAT0, LON0), pos)[1], local_xy((LAT0, LON0), pos)[0]
                closest = min(closest, math.hypot(n - cx[0], e - cx[1]))
                lm = rl.step(max(-1, min(1, thr + turn)), DT, t)
                rmo = rr.step(max(-1, min(1, thr - turn)), DT, t)
                boat.step((lm + rmo) / 2, (lm - rmo) / 2)
                t += DT
            log.close()
            self.assertTrue(m.done, m.state)
            self.assertGreater(closest, 2.0)               # ic halkaya hic girmedi
            self.assertIn("engel", states)                 # dolanma durumu bildirildi
            rows = [r.split(",") for r in open(log.path).read().strip().splitlines()[1:]]
            pts = [(float(r[2]), float(r[3])) for r in rows]
            for p in pts:                                   # dolanma sirasinda (dogu 35-55 arasi) olcum yok
                e = local_xy((LAT0, LON0), p)[0]
                self.assertFalse(36.5 < e < 53.5, e)
            self.assertTrue(all(r[11] == "1" for r in rows))  # olcumler hat 1'e yazildi
            self.assertGreater(len(pts), 40)

    def test_u_turn_arc_followed_without_recording(self):
        # hat 1 dogu 10->60 (kuzey 10), 3 m yaricapli yarim daire (merkez kuzey 13, dogu 60), hat 2 dogu 60->10
        # (kuzey 16). Yay 9 parca (bahr-gcs gibi U donusu); donuste olcum yok, tekne yayi izler.
        arc = [(13 - 3 * math.cos(math.radians(a)), 60 + 3 * math.sin(math.radians(a))) for a in range(0, 181, 20)]
        segs = [((10, 10), (10, 60), True, 1)]
        segs += [(arc[k], arc[k + 1], False, 2) for k in range(len(arc) - 1)]
        segs += [((16, 60), (16, 10), True, 2)]
        lines = [[offset(LAT0, LON0, *a), offset(LAT0, LON0, *b)] for a, b, *_ in segs]
        m = Mission().load("m10", lines, 1.0, 0.4, rec=[s[2] for s in segs], lanes=[s[3] for s in segs])
        with tempfile.TemporaryDirectory() as d:
            log = SurveyLog(d, "m10", 1.0)
            boat = Boat(heading=90)
            hc, rl, rr = HeadingController(), Ramp(1.5, 0.3), Ramp(1.5, 0.3)
            t, worst, states = 0.0, 0.0, set()
            while t < 600 and not m.done and not m.fault:
                pos, hdg, rate = boat.sensors()
                thr, turn = m.step(pos, hdg, rate, DT, hc)
                states.add(m.state.split(" ")[0])
                if m.on_survey_line:
                    log.maybe_record(pos, {"depth": 3.0}, None, hdg, {"type": "SIM"}, m.lane_no)
                n, e = local_xy((LAT0, LON0), pos)[1], local_xy((LAT0, LON0), pos)[0]
                if e > 62:  # donus bolgesi: yaydan (merkez 13,60 r=3) sapma
                    worst = max(worst, abs(math.hypot(n - 13, e - 60) - 3))
                lm = rl.step(max(-1, min(1, thr + turn)), DT, t)
                rmo = rr.step(max(-1, min(1, thr - turn)), DT, t)
                boat.step((lm + rmo) / 2, (lm - rmo) / 2)
                t += DT
            log.close()
            self.assertTrue(m.done, (m.state, m.fault))
            self.assertIn("dönüş", states)                    # "engel dolanılıyor" degil
            self.assertNotIn("engel", states)
            self.assertLess(worst, 2.0)                       # yay disina/icine 2 m'den fazla tasmadi
            with open(log.path) as fh:
                rows = [r.split(",") for r in fh.read().strip().splitlines()[1:]]
            east = [local_xy((LAT0, LON0), (float(r[2]), float(r[3])))[0] for r in rows]
            self.assertFalse([e for e in east if e > 61.5], "donuste olcum alinmamali")
            self.assertEqual(sorted({r[11] for r in rows}), ["1", "2"])

    def test_jump_resumes_from_chosen_point(self):
        # 2026-12-06 saha: tekne hat 1'de samandira halatina takildi, elle kurtarildi; operator hat 2'nin
        # ortasini (dogu 40) secti. Tekne oraya gider, hat 2'nin kalanini (40 -> 10) olcer, hat 3'u yapar;
        # hat 1'in kalani ve hat 2'nin 40-70 kismi olculmez.
        m = Mission().load("m11", RECT_LINES, 1.0, 0.4)
        boat = Boat(heading=0)
        run(boat, m, 40)                        # hat 1'e girdi
        self.assertLessEqual(m.seg, 1)
        m.pause("halat")
        boat.lat, boat.lon = offset(boat.lat, boat.lon, -3, 0)  # elle kurtarildi: biraz kenara cekildi
        boat.speed = boat.rate = 0.0
        self.assertEqual(m.jump(1, 30.0, "j1"), "")   # hat 2: dogu 70 -> 10, 30 m ileride = dogu 40
        self.assertEqual(m.info()["from_id"], "j1")
        self.assertEqual(m.seg, 2)
        with tempfile.TemporaryDirectory() as d:
            log = SurveyLog(d, "m11", 1.0)
            run(boat, m, 900, log=log)
            log.close()
            self.assertTrue(m.done, (m.state, m.fault))
            with open(log.path) as fh:
                rows = [r.split(",") for r in fh.read().strip().splitlines()[1:]]
        pts = [local_xy((LAT0, LON0), (float(r[2]), float(r[3]))) for r in rows]
        lane2 = [e for (e, n), r in zip(pts, rows) if r[11] == "2"]
        self.assertTrue(lane2)
        self.assertLess(max(lane2), 42.5)       # hat 2'de secilen noktadan (dogu 40) once olcum yok
        self.assertLess(min(lane2), 13)         # ve hattin sonuna kadar olculdu
        self.assertNotIn("1", {r[11] for r in rows})  # hat 1'e geri donulmedi
        self.assertIn("3", {r[11] for r in rows})

    def test_jump_rejects_bad_segment_and_works_after_done(self):
        m = Mission().load("m12", RECT_LINES, 1.0, 0.4)
        self.assertNotEqual(m.jump(7, 0.0), "")
        self.assertNotEqual(Mission().jump(0, 0.0), "")
        m.seg = 2 * len(RECT_LINES)             # tamamlanmis
        self.assertTrue(m.done)
        self.assertEqual(m.jump(2, 100.0), "")  # sondaki hatti tekrar: ilerleme hat boyuna kirpilir
        self.assertFalse(m.done)

    def test_log_skips_missing_depth(self):
        with tempfile.TemporaryDirectory() as d:
            log = SurveyLog(d, "m7", 1.0)
            self.assertIsNone(log.maybe_record((LAT0, LON0), {"depth": None}, None, 0, {}, 1))
            self.assertEqual((log.count, log.no_depth), (0, 1))
            log.close()


if __name__ == "__main__":
    unittest.main()
