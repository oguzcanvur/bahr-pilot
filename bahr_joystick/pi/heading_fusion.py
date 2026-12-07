"""GNSS cift anten yonu + IMU donusu: yon fuzyonu (INS'in yon kismi).

Durum: burun yonu psi (kuzeyden saat yonu, derece) ve IMU yon kaymasi b (derece/s). 2 durumlu Kalman:
  tahmin   : IMU'nun yon degisimi (BNO086 game rotation vector farki) ile psi ilerler, b cikarilir;
             belirsizlik zamanla buyur (jiroskop gurultusu + kayma belirsizligi).
  duzeltme : her yeni GNSS yon olcumunde (10 Hz) psi ve b duzeltilir. Olcum gurultusu fix turune gore:
             RTK FIX ~hdg_std, FLOAT daha guvensiz, digerleri cok guvensiz.
  reddetme : olcum tahminden 3 sigma'dan (en az 8°) fazla saparsa kullanilmaz (sahada gorulen ~208°
             sicrama gibi). Iyi kalitede ve kendi aralarinda tutarli olcumler 3 s boyunca hep
             reddedilirse filtre yanlistir (or. IMU sifirlandi): GNSS'e yeniden baslatilir.
  gecerlilik: tahmini hata (1 sigma) max_std_deg'i (5°) gecerse yon "yok" sayilir; otonom gidis durur.
GNSS yonu yokken IMU ile surdurulen yon "ins" kaynagi olarak bildirilir.

Donanimdan bagimsiz; tests/test_heading_fusion.py ile test edilir.
"""
import math

RTK_FIX = ("NARROW_INT", "L1_INT", "WIDE_INT", "INS_RTKFIXED")
RTK_FLOAT = ("NARROW_FLOAT", "L1_FLOAT", "IONOFREE_FLOAT", "INS_RTKFLOAT")


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def gnss_sigma(hdg):
    """HEADINGA kaydindan olcum gurultusu (derece, 1 sigma) ya da None (kullanma)."""
    t = hdg.get("type", "NONE")
    std = hdg.get("hdg_std")
    std = 2.0 if std is None else float(std)
    if t in RTK_FIX:
        return max(std, 0.3)
    if t in RTK_FLOAT:
        return max(std, 1.0) * 1.5
    if t == "NONE" or hdg.get("heading") is None:
        return None
    return max(std, 5.0) * 2.0


class HeadingFusion:
    """3 durumlu Kalman: psi (burun yonu), b (IMU kaymasi, deg/s), s (IMU olcek hatasi: IMU donusu (1+s) ile
    carpilir). 2026-12-05 saha kaydi: IMU (BNO086 game RV) hizli donuslerde GNSS'ten %13-30 farkli dondu, duz
    gidiste 0.1-0.8 deg/s kaydi; olcek hatasi modellenmedigi icin fuzyon dogru GNSS olcumlerini reddedip 15:03 ve
    15:58'de kendini yeniden baslatti. Olcek artik GNSS'ten ogreniliyor; donus buyudukce belirsizlik de buyuyor."""

    def __init__(self, gyro_noise=0.3, bias_walk=0.01, bias0=0.5, scale0=0.3, scale_walk=0.002,
                 scale_noise=0.15, gnss_latency_s=0.1, scale_max=0.4, max_std_deg=5.0,
                 gate_sigma=3.0, min_gate_deg=8.0, reinit_after_s=3.0, imu_timeout_s=0.3, max_rate_dps=250.0):
        self.scale_max = scale_max                  # olcek hatasi en cok +-%40
        self.gyro_noise = gyro_noise        # deg/sqrt(s): IMU yon artisinin gurultusu
        self.bias_walk = bias_walk          # (deg/s)/sqrt(s): kaymanin degisme hizi (sahada 0.1-0.8 deg/s gezdi)
        self.bias0 = bias0                  # deg/s: baslangicta kayma belirsizligi
        self.scale0 = scale0                # baslangicta olcek hatasi belirsizligi (0.3 = %30)
        self.scale_walk = scale_walk        # 1/sqrt(s): olcek hatasinin degisme hizi
        self.scale_noise = scale_noise      # her donusun ek belirsizligi (donus acisinin bu kadari)
        self.gnss_latency = gnss_latency_s  # GNSS yon olcumunun gecikmesi: hizli donuste olcum geride kalir
        self.max_std = max_std_deg
        self.gate_sigma, self.min_gate = gate_sigma, min_gate_deg
        self.reinit_after_s = reinit_after_s
        self.imu_timeout = imu_timeout_s
        self.max_rate = max_rate_dps
        self.reset()

    def reset(self):
        self.psi = None                     # derece
        self.b = 0.0                        # deg/s
        self.s = 0.0                        # olcek hatasi
        self.rate = 0.0                     # son IMU donus hizi (deg/s), gecikme payi icin
        self.P = [[0.0] * 3 for _ in range(3)]
        self.t = None                       # son tahmin zamani (monotonic)
        self._gyaw = None                   # son IMU game yaw
        self._imu_resets = None
        self._last_meas_t = None            # son islenen GNSS olcumunun zamani
        self.last_update_t = None           # son kabul edilen GNSS olcumu
        self.rejects = 0                    # toplam reddedilen
        self._reject_run = []               # ust uste reddedilen iyi olcumler: (t, z)
        self.reinits = 0
        self.last_event = ""

    # --- Kalman adimlari ---
    def _predict(self, dpsi, dt, extra_var=0.0):
        # psi' = psi + (1+s)*d - b*dt  ->  F = [[1, -dt, d], [0, 1, 0], [0, 0, 1]]
        self.psi = (self.psi + (1.0 + self.s) * dpsi - self.b * dt) % 360.0
        F = [[1.0, -dt, dpsi], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        P = self.P
        FP = [[sum(F[i][k] * P[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        N = [[sum(FP[i][k] * F[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
        N[0][0] += self.gyro_noise ** 2 * dt + (self.scale_noise * dpsi) ** 2 + extra_var
        N[1][1] += self.bias_walk ** 2 * dt
        N[2][2] += self.scale_walk ** 2 * dt
        self.P = N
        if dt > 0:
            self.rate = dpsi / dt

    def _init(self, z, sigma, now):
        self.psi, self.b, self.s = z % 360.0, 0.0, 0.0
        self.P = [[sigma * sigma, 0.0, 0.0], [0.0, self.bias0 ** 2, 0.0], [0.0, 0.0, self.scale0 ** 2]]
        self.last_update_t = now
        self._reject_run = []

    def _update(self, z, sigma, now, age=0.0, learn_scale=True):
        y = wrap180(z - self.psi)
        # olcum biraz gecikmeli: hizli donuste o gecikme kadar donus belirsizligi ekle
        r = sigma * sigma + (abs(self.rate) * (age + self.gnss_latency)) ** 2
        s = self.P[0][0] + r
        gate = max(self.min_gate, self.gate_sigma * math.sqrt(s))
        if abs(y) > gate:
            self.rejects += 1
            if sigma <= 2.0:  # yalnizca guvenilir olcumler yeniden baslatmayi tetikler
                # tutarlilik: tekne donerken z degisir ama filtre de IMU ile doner; bakilan, farkin
                # (y) sabit kalmasi = filtre sabit bir acıyla yanlis (tek tek sicramalar boyle olmaz)
                self._reject_run.append((now, y))
                self._reject_run = [(t, v) for t, v in self._reject_run if now - t <= self.reinit_after_s + 1]
                span = now - self._reject_run[0][0]
                ys = [v for _, v in self._reject_run]
                spread = max(abs(wrap180(v - ys[-1])) for v in ys)
                if span >= self.reinit_after_s and spread < 10.0:
                    self.reinits += 1
                    self.last_event = f"GNSS'e yeniden başlatıldı (fark {y:+.0f}°)"
                    self._init(z, sigma, now)
            return False
        self._reject_run = []
        P = self.P
        K = [P[i][0] / s for i in range(3)]
        if not learn_scale:
            # olcek gibi yavas degisen bir seyi gurultulu (FLOAT) olcumden ogrenme: 2026-12-05 kaydinda FLOAT
            # doneminde olcek -%40'a kaciyordu. Bu olcum olcek durumunu etkilemez (K[2]=0).
            K[2] = 0.0
        self.psi = (self.psi + K[0] * y) % 360.0
        self.b += K[1] * y
        self.s = max(-self.scale_max, min(self.scale_max, self.s + K[2] * y))
        # Joseph bicimi: P = (I-KH) P (I-KH)' + K r K'. K'yi elle degistirdigimiz icin (olcek) kisa bicim
        # (P - K H P) kovaryansi bozuyordu (negatif varyans); bu bicim her kazancta pozitif kalir.
        A = [[(1.0 if i == j else 0.0) - (K[i] if j == 0 else 0.0) for j in range(3)] for i in range(3)]
        AP = [[sum(A[i][k] * P[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        self.P = [[sum(AP[i][k] * A[j][k] for k in range(3)) + K[i] * r * K[j] for j in range(3)]
                  for i in range(3)]
        self.last_update_t = now
        return True

    # --- dis arayuz ---
    def step(self, now, imu, gnss_hdg):
        """Her kontrol dongusunde cagir.
        imu: imu_reader.latest() (gyaw: + saatin tersi, age, resets) ya da None.
        gnss_hdg: gnss_reader.latest()['hdg'] (heading = BURUN yonu, ofset uygulanmis; age) ya da None."""
        # 1) tahmin: IMU yon degisimi
        imu_ok = bool(imu) and imu.get("age", 1e9) < self.imu_timeout and imu.get("gyaw") is not None
        if self.psi is not None and self.t is not None:
            dt = max(0.0, now - self.t)
            if imu_ok:
                g = imu["gyaw"]
                if self._gyaw is None or imu.get("resets") != self._imu_resets:
                    self._predict(0.0, dt, extra_var=(20.0 * dt) ** 2)  # IMU yeni basladi/sifirlandi
                else:
                    dpsi = -wrap180(g - self._gyaw)  # gyaw saatin tersi + -> burun saat yonu +
                    if abs(dpsi) > self.max_rate * max(dt, 0.02):
                        self._predict(0.0, dt, extra_var=(20.0 * dt) ** 2)
                    else:
                        self._predict(dpsi, dt)
            else:  # IMU yok: tekne donuyor olabilir, belirsizlik hizla buyur
                self._predict(0.0, dt, extra_var=(30.0 * dt) ** 2)
        if imu_ok:
            self._gyaw, self._imu_resets = imu["gyaw"], imu.get("resets")
        else:
            self._gyaw = None
        self.t = now

        # 2) duzeltme: yeni GNSS yon olcumu
        if gnss_hdg and gnss_hdg.get("heading") is not None:
            mt = now - float(gnss_hdg.get("age") or 0.0)
            new = self._last_meas_t is None or mt > self._last_meas_t + 1e-3
            sigma = gnss_sigma(gnss_hdg)
            if new and sigma is not None:
                self._last_meas_t = mt
                z = float(gnss_hdg["heading"]) % 360.0
                if self.psi is None:
                    if sigma <= 3.0 or not imu_ok:  # ilk deger icin guvenilir olcum bekle
                        self._init(z, sigma, now)
                        self.last_event = "başlatıldı"
                else:
                    # olcek yalnizca RTK FIX yonden ogrenilir (FLOAT gurultusu olcegi kaydiriyordu). Esik
                    # belirsizlige gore degil fix turune gore: 2026-12-05'te FIX'in hdg_std'si 2-5° idi.
                    self._update(z, sigma, now, age=float(gnss_hdg.get("age") or 0.0),
                                 learn_scale=gnss_hdg.get("type") in RTK_FIX)

    @property
    def std(self):
        return math.sqrt(max(0.0, self.P[0][0])) if self.psi is not None else None

    @property
    def valid(self):
        return self.psi is not None and self.std <= self.max_std

    def heading(self):
        """Navigasyon icin burun yonu ya da None (baslamadi / hata 5°'yi gecti)."""
        return self.psi if self.valid else None

    def source(self, now):
        if self.psi is None:
            return None
        if self.last_update_t is not None and now - self.last_update_t < 1.0:
            return "gnss"   # GNSS ile guncel (IMU ile purussuzlestirilmis)
        return "ins"        # GNSS yonu yok, IMU ile surduruluyor

    def info(self, now):
        return {"deg": None if self.psi is None else round(self.psi, 2),
                "std": None if self.psi is None else round(self.std, 2),
                "valid": self.valid, "src": self.source(now),
                "bias": round(self.b, 4), "scale": round(self.s, 3), "gnss_age": None if self.last_update_t is None
                else round(now - self.last_update_t, 1),
                "rejects": self.rejects, "reinits": self.reinits, "event": self.last_event}
