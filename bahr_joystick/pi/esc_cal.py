"""ESC notr / olu bolge bulma araci (Pi tarafi).

Tek bir kanala adim adim darbe genisligi verir; motorun hangi degerde donmeye
basladigini gozle. Her adim ekrana zaman damgasiyla basilir.

  python3 esc_cal.py --ch 0 --start 1500 --stop 1560 --step 5 --hold 3
  python3 esc_cal.py --ch 0 --start 1500 --stop 1440 --step 5 --hold 3   (geri yon)
  python3 esc_cal.py --ch 0 --start 1500 --stop 1500                     (sadece notr)

Kanal 0 = sol (GPIO18), kanal 1 = sag (GPIO19). Diger kanal her zaman notrde tutulur.
Basta --arm-time saniye notr verilir (ESC silahlansin diye). Cikista ve hata
durumunda iki kanal notre alinir. boat_control.py ile ayni anda calistirma.
"""
import argparse
import time

from boat_control import SysfsPwm, ignore_signals

HARD_MIN, HARD_MAX = 1300, 1700  # %30 guc sinirina denk; bu aletle disina cikilmaz


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ch", type=int, choices=(0, 1), required=True)
    ap.add_argument("--start", type=int, default=1500)
    ap.add_argument("--stop", type=int, default=1500)
    ap.add_argument("--step", type=int, default=5)
    ap.add_argument("--hold", type=float, default=3.0, help="her adimda bekleme, saniye")
    ap.add_argument("--neutral-us", type=int, default=1500)
    ap.add_argument("--arm-time", type=float, default=3.0)
    args = ap.parse_args()
    for v in (args.start, args.stop):
        if not HARD_MIN <= v <= HARD_MAX:
            raise SystemExit(f"{v} us izinli aralik disinda ({HARD_MIN}-{HARD_MAX})")

    step = abs(args.step) or 1
    if args.stop < args.start:
        step = -step
    values = list(range(args.start, args.stop + (1 if step > 0 else -1), step))

    pwm = SysfsPwm(args.neutral_us)
    name = "sol" if args.ch == 0 else "sag"
    try:
        print(f"{time.strftime('%T')}  notr {args.neutral_us} us, {args.arm_time:.0f} s (ESC silahlanmasi)", flush=True)
        time.sleep(args.arm_time)
        for us in values:
            out = [args.neutral_us, args.neutral_us]
            out[args.ch] = us
            pwm.write(*out)
            print(f"{time.strftime('%T')}  {name} = {us} us  (fark {us - args.neutral_us:+d})", flush=True)
            time.sleep(args.hold)
    except KeyboardInterrupt:
        pass
    finally:
        ignore_signals()
        pwm.close()


if __name__ == "__main__":
    main()
