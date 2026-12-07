"""Katamaran diferansiyel itki karistiricisi ve rampa sinirlayici.

Donanimdan bagimsiz saf fonksiyonlar; tests/test_mixer.py ile test edilir.
"""
import math


def clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


def mix(thr, yaw):
    """throttle (+ ileri) ve yaw (+ saga don) -> (sol, sag), her biri -1..1.

    Doyma olursa iki motor ayni oranla kucultulur; donus istegi kaybolmaz.
    """
    thr, yaw = clamp(thr), clamp(yaw)
    left, right = thr + yaw, thr - yaw
    m = max(1.0, abs(left), abs(right))
    return left / m, right / m


def to_us(v, neutral=1500, span=500, deadband=0, reverse=False):
    """-1..1 komutu ESC darbe genisligine (us) cevirir.

    deadband: ESC'nin notr cevresinde tepki vermedigi bolge (us); sifir disindaki
    komutlar bu bolgenin disindan baslatilir.
    """
    v = clamp(v)
    if reverse:
        v = -v
    if abs(v) < 1e-3:
        return neutral
    return round(neutral + math.copysign(deadband + abs(v) * (span - deadband), v))


class Ramp:
    """Komut degisimini sinirlar; yon degisirken notrde reverse_hold saniye bekler."""

    def __init__(self, rate=1.5, reverse_hold=0.3):
        self.rate = rate                  # birim / saniye (0 -> 1 icin 1/rate saniye)
        self.reverse_hold = reverse_hold
        self.value = 0.0
        self._hold_until = 0.0

    def reset(self):
        self.value = 0.0
        self._hold_until = 0.0

    def step(self, target, dt, now):
        if now < self._hold_until:
            return self.value
        crossing = self.value * target < 0
        goal = 0.0 if crossing else target
        step = self.rate * dt
        if abs(goal - self.value) <= step:
            self.value = goal
        else:
            self.value += math.copysign(step, goal - self.value)
        if crossing and self.value == 0.0:
            self._hold_until = now + self.reverse_hold
        return self.value
