"""Yon tutma (heading hold) kontrolcusu. Donanimdan bagimsiz; tests/test_heading.py ile test edilir.

Isaret kurali: + = saga / saat yonu (ustten bakinca). yaw_deg ve rate_dps bu isarette verilir;
cikis da mixer'in donus girisiyle ayni isarettedir (+ = saga don).

- Donus girisi olu bolgenin disindaysa: istenen donus hizi = giris * max_rate.
- Giris birakilinca: once donus durdurulur (hiz < settle_rate), sonra o anki yon hedef alinir
  ve tutulur.
- Ic dongu donus hizini PI + ileri besleme ile izler.
- Kacak korumasi: yon hatasi fault_time boyunca fault_err'den buyukse ya da donus hizi
  runaway_time boyunca runaway_rate'i asarsa `fault` olur (ornegin IMU ters monte edilmis).
"""


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def _clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


class HeadingController:
    def __init__(self, max_rate=30.0, k_heading=1.5, kp=0.02, ki=0.01, ff=0.5, i_limit=0.4,
                 deadband=0.05, settle_rate=5.0, fault_err=30.0, fault_time=2.0,
                 runaway_rate=50.0, runaway_time=1.5):
        self.max_rate, self.k_heading = max_rate, k_heading
        self.kp, self.ki, self.ff, self.i_limit = kp, ki, ff, i_limit
        self.deadband, self.settle_rate = deadband, settle_rate
        self.fault_err, self.fault_time = fault_err, fault_time
        self.runaway_rate, self.runaway_time = runaway_rate, runaway_time
        self.reset()

    def reset(self):
        self.target = None
        self.integ = 0.0
        self.fault = ""
        self._err_t = self._run_t = 0.0
        self._opp_t, self._opp_rate0 = 0.0, None

    def step(self, turn_in, yaw_deg, rate_dps, dt):
        """-> (donus komutu -1..1, istenen donus hizi deg/s). fault varsa komut 0."""
        if self.fault:
            return 0.0, 0.0
        if abs(turn_in) > self.deadband:
            self.target = None
            r_des = turn_in * self.max_rate
        elif self.target is None and abs(rate_dps) > self.settle_rate:
            r_des = 0.0  # birakildi, once dur
        else:
            if self.target is None:
                self.target = yaw_deg
            r_des = _clamp(self.k_heading * wrap180(self.target - yaw_deg), -self.max_rate, self.max_rate)
        return self._rate_loop(r_des, yaw_deg, rate_dps, dt, check_heading=True)

    def step_to(self, target_deg, yaw_deg, rate_dps, dt):
        """Disaridan verilen yone don (navigasyon). Buyuk yon farki normal oldugundan
        'yon hatasi duzelmedi' korumasi burada kapali; ters donus ve kacak korumasi acik."""
        if self.fault:
            return 0.0, 0.0
        self.target = target_deg
        r_des = _clamp(self.k_heading * wrap180(target_deg - yaw_deg), -self.max_rate, self.max_rate)
        return self._rate_loop(r_des, yaw_deg, rate_dps, dt, check_heading=False)

    def _rate_loop(self, r_des, yaw_deg, rate_dps, dt, check_heading):
        err = r_des - rate_dps
        self.integ = _clamp(self.integ + self.ki * err * dt, -self.i_limit, self.i_limit)
        u = _clamp(self.ff * r_des / self.max_rate + self.kp * err + self.integ)

        heading_err = abs(wrap180(self.target - yaw_deg)) if check_heading and self.target is not None else 0.0
        self._err_t = self._err_t + dt if heading_err > self.fault_err else 0.0
        self._run_t = self._run_t + dt if abs(rate_dps) > self.runaway_rate else 0.0
        # komutun tersine donup hizlaniyorsa IMU isareti ters (normalde ters yonde yavaslar)
        if u * rate_dps < 0 and abs(u) > 0.2 and abs(rate_dps) > 10.0:
            if self._opp_rate0 is None:
                self._opp_rate0 = abs(rate_dps)
            self._opp_t += dt
        else:
            self._opp_t, self._opp_rate0 = 0.0, None
        if self._opp_t > 0.6 and abs(rate_dps) > self._opp_rate0 + 5.0:
            self.fault = (f"tekne komutun tersine dönüyor ({rate_dps:+.0f}°/s), "
                          "IMU yönü ters olabilir")
        elif self._err_t > self.fault_time:
            self.fault = f"yön hatası {heading_err:.0f}° {self.fault_time:.0f} sn düzelmedi (IMU yönü ters mi?)"
        elif self._run_t > self.runaway_time:
            self.fault = f"dönüş hızı {abs(rate_dps):.0f}°/s çok yüksek (IMU yönü ters mi?)"
        if self.fault:
            self.integ = 0.0
            return 0.0, 0.0
        return u, r_des
