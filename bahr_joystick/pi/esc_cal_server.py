"""ESC kalibrasyon sunucusu (Pi tarafi).

Laptoptaki esc_cal_gui.py'den UDP ile {sid, seq, ch, us} alir ve sadece o kanala
o darbe genisligini verir; diger kanal notrde kalir. Laptopa uygulanan degeri
geri yollar.

  python3 esc_cal_server.py            # kuru calisma, pinlere yazmaz
  python3 esc_cal_server.py --pwm      # gercek PWM

Guvenlik: deger 1300-1700 us ile sinirli; --timeout saniye komut gelmezse iki
kanal notre doner; cikista notr verilip PWM kapatilir. boat_control.py ile ayni
anda calistirma (ayni PWM kanallari ve port).
"""
import argparse
import json
import signal
import socket
import time

from boat_control import DryRun, SysfsPwm, ignore_signals

HARD_MIN, HARD_MAX = 1300, 1700
STATUS_HZ = 10


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=5006)
    ap.add_argument("--pwm", action="store_true")
    ap.add_argument("--neutral-us", type=int, default=1500)
    ap.add_argument("--timeout", type=float, default=0.5)
    args = ap.parse_args()
    neutral = args.neutral_us

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(0.02)

    out = SysfsPwm(neutral) if args.pwm else DryRun(neutral)

    def on_sigterm(*_):
        ignore_signals()  # timeout+pkill ayni anda iki sinyal yollayabiliyor
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_sigterm)
    signal.signal(signal.SIGINT, on_sigterm)

    cmd, client, last_rx, last_status = None, None, -1e9, 0.0
    applied = [neutral, neutral]
    print(f"[cal] UDP {args.port} dinleniyor, mod={out.mode}", flush=True)
    try:
        while True:
            try:
                data, addr = sock.recvfrom(1024)
                msg = json.loads(data)
                new = {"sid": str(msg["sid"]), "seq": int(msg["seq"]), "ch": int(msg["ch"]), "us": int(msg["us"])}
                if new["ch"] in (0, 1) and (cmd is None or new["sid"] != cmd["sid"] or new["seq"] > cmd["seq"]):
                    if client != addr:
                        print(f"[cal] istemci: {addr[0]}:{addr[1]}", flush=True)
                    cmd, client, last_rx = new, addr, time.monotonic()
            except socket.timeout:
                pass
            except (ValueError, KeyError, TypeError):
                pass

            now = time.monotonic()
            link_ok = now - last_rx < args.timeout
            target = [neutral, neutral]
            if cmd and link_ok:
                target[cmd["ch"]] = max(HARD_MIN, min(HARD_MAX, cmd["us"]))
            if target != applied:
                out.write(*target)
                print(f"[cal] {time.strftime('%T')} sol={target[0]} sag={target[1]}"
                      + ("" if link_ok else "  (baglanti yok -> notr)"), flush=True)
                applied = target

            if client and now - last_status >= 1.0 / STATUS_HZ:
                last_status = now
                status = {"left_us": applied[0], "right_us": applied[1], "link": link_ok, "mode": out.mode}
                try:
                    sock.sendto(json.dumps(status).encode(), client)
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        ignore_signals()
        out.close()


if __name__ == "__main__":
    main()
