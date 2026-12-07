import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from heading_fusion import HeadingFusion, wrap180  # noqa: E402

DT = 0.02  # boat_control 50 Hz


class Sim:
    """Gercek burun yonu + kaymali IMU (game yaw, saatin tersi +) + 10 Hz GNSS yonu."""

    def __init__(self, seed=1, drift=0.5, hdg0=40.0, imu_scale=1.0):
        self.rng = random.Random(seed)
        self.imu_scale = imu_scale       # IMU donusu gercegin bu kadari (sahada 1.13-1.3 olculdu)
        self.t = 0.0
        self.psi = hdg0                  # gercek burun yonu
        self.gyaw = 123.0                # IMU kendi sifirindan baslar (kuzeyle ilgisi yok)
        self.drift = drift               # deg/s IMU kaymasi
        self.resets = 0
        self.next_gnss = 0.0
        self.gnss_mode = "fix"           # fix / float / none
        self.last_meas = None
        self.outlier_at = None

    def rate(self):  # S cizen tekne: 20 s'de bir yon degistiren donus
        return 15.0 * math.sin(2 * math.pi * self.t / 40.0)

    def step(self):
        r = self.rate()
        self.psi = (self.psi + r * DT) % 360
        self.gyaw = (self.gyaw - (r * self.imu_scale + self.drift) * DT + self.rng.gauss(0, 0.01)) % 360
        self.t += DT
        imu = {"gyaw": self.gyaw, "age": 0.01, "resets": self.resets}
        hdg = self.last_meas
        if self.t >= self.next_gnss:
            self.next_gnss += 0.1
            if self.gnss_mode == "none":
                self.last_meas = hdg = None
            else:
                fix = self.gnss_mode == "fix"
                std = 0.4 if fix else 11.0
                z = self.psi + self.rng.gauss(0, std)
                if self.outlier_at is not None and abs(self.t - self.outlier_at) < 0.05:
                    z += 208.0
                self.last_meas = hdg = {"type": "NARROW_INT" if fix else "NARROW_FLOAT", "heading": z % 360,
                                        "hdg_std": std, "age": 0.0, "_t": self.t}
        elif hdg is not None:  # ayni olcum tekrar okunuyor (yasi buyur)
            hdg = dict(hdg, age=self.t - hdg["_t"])
        return imu, hdg


def run(sim, f, seconds, on_step=None):
    errs = []
    for _ in range(int(seconds / DT)):
        imu, hdg = sim.step()
        f.step(sim.t, imu, hdg)
        if f.psi is not None:
            errs.append(wrap180(f.psi - sim.psi))
        if on_step:
            on_step(sim, f)
    return errs


def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float("nan")


class HeadingFusionTest(unittest.TestCase):
    def test_rtk_fix_tracks_and_smooths(self):
        sim, f = Sim(), HeadingFusion()
        errs = run(sim, f, 120)
        self.assertTrue(f.valid)
        self.assertLess(rms(errs[-1000:]), 0.4)        # ham GNSS gurultusu 0.4°: fuzyon daha iyi
        self.assertLess(max(abs(e) for e in errs[-1000:]), 1.0)

    def test_learns_gyro_drift(self):
        sim, f = Sim(drift=0.5), HeadingFusion()
        run(sim, f, 180)
        # IMU yon degisimi = -(gyaw farki) = gercek + kayma -> b ~ +0.5
        self.assertAlmostEqual(f.b, 0.5, delta=0.1)

    def test_rejects_208_degree_jump(self):
        sim, f = Sim(), HeadingFusion()
        run(sim, f, 30)
        sim.outlier_at = sim.t + 1.0
        errs = run(sim, f, 5)
        self.assertGreaterEqual(f.rejects, 1)
        self.assertLess(max(abs(e) for e in errs), 1.5)

    def test_float_period_much_better_than_raw(self):
        sim, f = Sim(), HeadingFusion()
        run(sim, f, 60)                               # once FIX ile kaymayi ogren
        sim.gnss_mode = "float"                       # sahadaki gibi ±11°
        errs = run(sim, f, 60)
        self.assertTrue(f.valid)
        self.assertLess(rms(errs), 3.0)               # ham olcum 11° RMS

    def test_outage_coasts_then_declares_invalid(self):
        sim, f = Sim(), HeadingFusion()
        run(sim, f, 120)
        sim.gnss_mode = "none"
        seen = {}

        def check(s, fu):
            if fu.valid:
                seen["last_valid_err"] = abs(wrap180(fu.psi - s.psi))
                seen["last_valid_std"] = fu.std
                seen["t_valid"] = s.t
            seen.setdefault("src_ins", fu.source(s.t) == "ins")

        start = sim.t
        run(sim, f, 1800, check)
        # 2026-12-05 saha verisiyle (kayma 0.1-0.8 deg/s gezdi, donuste olcek hatasi) belirsizlik daha hizli
        # buyuyor: ~2 dk yerine ~50 s. Kural ayni (hata 5°'yi gecince dur), tahmin gercekci.
        self.assertGreater(seen["t_valid"] - start, 30)   # en az 30 s IMU ile surer
        self.assertFalse(f.valid)                          # sonunda hata 5°'yi gecer -> yon yok
        self.assertIsNone(f.heading())
        self.assertLess(seen["last_valid_err"], 3 * seen["last_valid_std"] + 0.5)
        self.assertEqual(f.source(sim.t), "ins")

    def test_imu_reset_does_not_jump_heading(self):
        sim, f = Sim(), HeadingFusion()
        run(sim, f, 60)
        sim.gyaw = (sim.gyaw + 90) % 360               # IMU yeniden basladi: kendi sifiri degisti
        sim.resets += 1
        errs = run(sim, f, 10)
        self.assertLess(max(abs(e) for e in errs), 2.0)

    def test_wrong_start_is_corrected_by_reinit(self):
        sim, f = Sim(), HeadingFusion()
        f.step(0.0, {"gyaw": sim.gyaw, "age": 0.0, "resets": 0},
               {"type": "NARROW_INT", "heading": (sim.psi + 150) % 360, "hdg_std": 0.4, "age": 0.0})
        errs = run(sim, f, 10)
        self.assertGreaterEqual(f.reinits, 1)
        self.assertLess(abs(errs[-1]), 1.0)

    def test_imu_scale_error_is_learned_without_rejecting_gnss(self):
        # 2026-12-05 saha: IMU donusu GNSS'ten %13-30 fazla; eski filtre 1399 dogru GNSS olcumunu reddetti
        sim, f = Sim(imu_scale=1.25, drift=0.3), HeadingFusion()
        run(sim, f, 60)
        errs = run(sim, f, 120)
        self.assertEqual(f.reinits, 0)
        self.assertLess(f.rejects, 5)
        self.assertAlmostEqual(f.s, -0.2, delta=0.05)        # 1/1.25 = 0.8 -> s ~ -0.2
        self.assertLess(rms(errs[-3000:]), 0.5)
        sim.gnss_mode = "none"                               # GNSS kesilince ogrenilen olcekle surer
        errs = run(sim, f, 20)
        self.assertLess(max(abs(e) for e in errs), 3.0)

    def test_float_measurements_do_not_teach_scale(self):
        sim, f = Sim(imu_scale=1.0), HeadingFusion()
        run(sim, f, 30)
        sim.gnss_mode = "float"                              # +-11 deg gurultu
        run(sim, f, 120)
        self.assertLess(abs(f.s), 0.05)

    def test_no_imu_falls_back_quickly(self):
        sim, f = Sim(), HeadingFusion()
        run(sim, f, 30)
        f.step(sim.t + 0.5, None, None)               # IMU yok, GNSS yok: belirsizlik hizla buyur
        f.step(sim.t + 1.0, None, None)
        self.assertFalse(f.valid)


if __name__ == "__main__":
    unittest.main()
