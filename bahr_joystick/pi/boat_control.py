"""BAHR tekne kontrol servisi (Pi tarafi).

Laptoptaki joystick_gui.py'den UDP ile {sid, seq, arm, thr, yaw} alir, diferansiyel
itkiye cevirir ve iki ESC'ye PWM yazar. Laptopa durum paketi geri yollar.

Varsayilan mod KURU CALISMA'dir: hicbir pine yazilmaz, sadece degerler basilir.
Gercek PWM icin --pwm gerekir (pwm-2chan overlay'i: GPIO18 = sol, GPIO19 = sag).

Guvenlik:
  - --timeout saniye komut gelmezse disarm olur, iki motor aninda notre alinir.
  - Arm sadece joystick ortadayken ve once DISARM goruldukten sonra kabul edilir
    (acilista, yeni istemcide ve baglanti kopmasindan sonra ARMED kalan bir
    pencere tekneyi kendiliginden silahlandiramaz).
  - --limit ile azami guc sinirlanir (ilk denemeler icin varsayilan %30).
  - Cikista (Ctrl+C, SIGTERM, hata) motorlar notre alinir ve PWM kapatilir.

IMU (BNO086, I2C 0x4B) ayri bir surecte okunur ve durum paketine eklenir; IMU
takilsa bile motor dongusu calismaya devam eder. IMU kutuphanesi venv'de oldugu
icin ~/bahr-boat/.venv/bin/python ile calistir; --no-imu ile kapatilir.
"""
import argparse
import glob
import json
import math
import os
import re
import signal
import socket
import time

from clock_sync import ClockSync
from heading import HeadingController
from heading_fusion import HeadingFusion
from mixer import Ramp, clamp, mix, to_us
from mission import Mission, SurveyLog
from obstacles import Obstacles
from navigator import Navigator

SURVEY_DIR = os.path.expanduser("~/bahr-boat/surveys")

LOOP_HZ = 50
STATUS_HZ = 10
PWM_PERIOD_NS = 20_000_000  # 50 Hz


class DryRun:
    mode = "dry-run"

    def __init__(self, neutral):
        self._last = None
        self._last_print = 0.0
        self.write(neutral, neutral)

    def write(self, left_us, right_us):
        now = time.monotonic()
        if (left_us, right_us) != self._last and now - self._last_print > 0.2:
            print(f"[dry-run] sol={left_us} us  sag={right_us} us", flush=True)
            self._last, self._last_print = (left_us, right_us), now

    def close(self):
        print("[dry-run] kapandi", flush=True)


class SysfsPwm:
    """Donanim PWM'i /sys/class/pwm uzerinden surer (kanal 0 = sol, kanal 1 = sag)."""

    mode = "pwm"

    def __init__(self, neutral):
        self.neutral = neutral
        self.chip = self._find_chip()
        self.channels = []
        for ch in (0, 1):
            path = f"{self.chip}/pwm{ch}"
            if not os.path.isdir(path):
                self._put(f"{self.chip}/export", ch)
                for _ in range(50):          # udev izinleri gelene kadar bekle
                    if os.access(f"{path}/period", os.W_OK):
                        break
                    time.sleep(0.02)
            self._put(f"{path}/period", PWM_PERIOD_NS)
            self._put(f"{path}/duty_cycle", neutral * 1000)
            self._put(f"{path}/enable", 1)
            self.channels.append(path)
        print(f"[pwm] {self.chip} hazir, iki kanal {neutral} us", flush=True)

    @staticmethod
    def _find_chip():
        for chip in sorted(glob.glob("/sys/class/pwm/pwmchip*")):
            with open(f"{chip}/npwm") as f:
                if int(f.read()) >= 2:
                    return chip
        raise SystemExit("PWM bulunamadi: config.txt'de pwm-2chan overlay'i acik mi?")

    @staticmethod
    def _put(path, value):
        with open(path, "w") as f:
            f.write(str(value))

    def write(self, left_us, right_us):
        for path, us in zip(self.channels, (left_us, right_us)):
            self._put(f"{path}/duty_cycle", us * 1000)

    def close(self):
        for path in self.channels:
            try:
                self._put(f"{path}/duty_cycle", self.neutral * 1000)
            except OSError:
                pass
        time.sleep(0.1)  # ESC notr darbesini gorsun
        for path in self.channels:
            try:
                self._put(f"{path}/enable", 0)
            except OSError:
                pass
        print("[pwm] notr verildi ve kapatildi", flush=True)


def parse_cmd(data):
    """Gelen paketi dogrular; bozuksa None."""
    try:
        msg = json.loads(data)
        cmd = {
            "sid": str(msg["sid"]),
            "seq": int(msg["seq"]),
            "arm": bool(msg["arm"]),
            "thr": float(msg["thr"]),
            "yaw": float(msg["yaw"]),
            "hh": bool(msg.get("hh", False)),  # yon tutma; eski istemciler gondermez
            "nav": None,
            "mission": None,
        }
        mi = msg.get("mission")
        if mi:  # {"id", "run"}: yuklu gorevi yurut / duraklat
            cmd["mission"] = {"id": str(mi["id"]), "run": bool(mi["run"]), "from": None}
            fr = mi.get("from")
            if fr:  # [parca (0..), ilerleme m, istek id]: duraklatilmis gorevi bu noktadan surdur
                cmd["mission"]["from"] = (int(fr[0]), max(0.0, float(fr[1])), str(fr[2])[:40])
        n = msg.get("nav")
        if n:  # {"id", "lat", "lon", "cruise"}: bu noktaya git
            cmd["nav"] = {"id": str(n["id"]), "lat": float(n["lat"]), "lon": float(n["lon"]),
                          "cruise": clamp(float(n.get("cruise", 0.3)), 0.0, 1.0)}
            if not (-90 <= cmd["nav"]["lat"] <= 90 and -180 <= cmd["nav"]["lon"] <= 180):
                return None
    except (ValueError, KeyError, TypeError):
        return None
    if not (math.isfinite(cmd["thr"]) and math.isfinite(cmd["yaw"])):
        return None
    cmd["thr"], cmd["yaw"] = clamp(cmd["thr"]), clamp(cmd["yaw"])
    return cmd


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--pwm", action="store_true", help="gercek PWM cikisi (yoksa kuru calisma)")
    ap.add_argument("--limit", type=float, default=0.3, help="azami guc, 0..1 (varsayilan 0.3)")
    ap.add_argument("--timeout", type=float, default=0.5, help="komut zaman asimi, saniye")
    ap.add_argument("--rate", type=float, default=1.5, help="rampa hizi, birim/saniye")
    ap.add_argument("--reverse-hold", type=float, default=0.3, help="yon degisiminde notr bekleme, saniye")
    ap.add_argument("--neutral-us", type=int, default=1485, help="2026-10-28 olcumu, iki ESC icin")
    ap.add_argument("--span-us", type=int, default=485, help="notr +/- span; 1485+/-485 = 1000..1970")
    ap.add_argument("--deadband-us", type=int, default=0)
    # 2026-10-28: iki motor da ters donuyordu (ileri komut -> geri); iki kanal da ters
    ap.add_argument("--reverse-left", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--reverse-right", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--imu", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--echomap", default="default", help="echoMAP seri portu; 'off' ile kapatilir")
    ap.add_argument("--gnss", default="default", help="cift antenli GNSS seri portu; 'off' ile kapatilir")
    ap.add_argument("--rtcm-port", type=int, default=5006,
                    help="PC'deki NTRIP istemcisinden RTK duzeltmesi (RTCM3) icin UDP portu; 0 = kapali")
    # antenler yan yana. 2026-11-03: -90 varsayimi ile harita 272 gosterdi, kullanici gercek burnu
    # 90 derece saatin tersinde (~182) dogruladi -> -180. Yanlissa navigator 'hedeften uzaklasiyor' ile durur.
    ap.add_argument("--gnss-heading-offset", type=float, default=-180.0,
                    help="burun yonu = GNSS cift anten yonu + bu deger (derece)")
    ap.add_argument("--imu-heading-offset", type=float, default=0.0,
                    help="yedek yon: burun = -IMU pusula yaw + bu deger (dogrulanmadi)")
    args = ap.parse_args()

    imu = None
    if args.imu:  # soket ve sinyal ayarlarindan once: alt surec bunlari miras almasin
        from imu_reader import ImuReader
        imu = ImuReader()

    depth = None
    if args.echomap != "off":
        from depth_reader import DEFAULT_PORT, DepthReader
        depth = DepthReader(DEFAULT_PORT if args.echomap == "default" else args.echomap)

    gnss = None
    if args.gnss != "off":
        from gnss_reader import DEFAULT_PORT as GNSS_PORT, GnssReader
        gnss = GnssReader(GNSS_PORT if args.gnss == "default" else args.gnss)
    rtcm = None
    if gnss and args.rtcm_port:  # duzeltmeler GNSS okuyucusunun actigi ayni porta yazilir
        from rtcm_rx import RtcmReceiver
        try:
            rtcm = RtcmReceiver(gnss, args.rtcm_port)
            print(f"[rtcm] UDP {args.rtcm_port} dinleniyor (RTK duzeltmesi -> GNSS)", flush=True)
        except OSError as e:  # port dolu vb.: RTK olmadan devam
            print(f"[rtcm] acilamadi: {e}", flush=True)
    limit = clamp(args.limit, 0.0, 1.0)

    def us(v, reverse):
        return to_us(v, args.neutral_us, args.span_us, args.deadband_us, reverse)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.settimeout(1.0 / LOOP_HZ)

    out = SysfsPwm(args.neutral_us) if args.pwm else DryRun(args.neutral_us)
    def on_sigterm(*_):
        ignore_signals()  # hemen: timeout+pkill ayni anda iki sinyal yollayabiliyor
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_sigterm)
    signal.signal(signal.SIGINT, on_sigterm)

    ramp_l, ramp_r = Ramp(args.rate, args.reverse_hold), Ramp(args.rate, args.reverse_hold)
    hc = HeadingController()
    hh = {"state": "kapali"}
    nav = Navigator()

    # yon fuzyonu (GNSS cift anten + IMU): IMU varsa navigasyon bunu kullanir, yoksa ham GNSS yonu
    fusion = HeadingFusion() if imu else None
    fusion_state = {"valid": None, "event": ""}

    def gnss_bow_hdg(g):
        """HEADINGA kaydi, yonu anten yonunden BURUN yonune cevrilmis (ofset) ya da None."""
        h = (g or {}).get("hdg")
        if not h or h.get("type") == "NONE" or h.get("heading") is None:
            return None
        return dict(h, heading=(h["heading"] + args.gnss_heading_offset) % 360.0)

    def update_fusion(now):
        if not fusion:
            return
        fusion.step(now, imu.latest(), gnss_bow_hdg(gnss.latest() if gnss else None))
        if fusion.valid != fusion_state["valid"]:  # gecerlilik degisince log'a yaz
            fusion_state["valid"] = fusion.valid
            print(f"[yon] fuzyon {'GECERLI' if fusion.valid else 'GECERSIZ'} "
                  f"(hata ±{fusion.std or 0:.1f}°, kaynak {fusion.source(now)})", flush=True)
        if fusion.last_event and fusion.last_event != fusion_state["event"]:
            fusion_state["event"] = fusion.last_event
            print(f"[yon] {fusion.last_event} · reddedilen GNSS olcumu {fusion.rejects}", flush=True)

    def bow_heading():
        """Haritadaki ok icin burun yonu: fuzyon (src gnss = GNSS ile guncel, ins = IMU ile surduruluyor),
        IMU yoksa ham GNSS; ikisi de yoksa IMU pusulasi (yalniz gosterim, navigasyonda kullanilmaz)."""
        now = time.monotonic()
        if fusion and fusion.valid:
            return {"deg": round(fusion.psi, 1), "src": fusion.source(now), "std": round(fusion.std, 1)}
        if not fusion:
            _, h = gnss_fix()
            if h is not None:
                return {"deg": round(h, 1), "src": "gnss"}
        im = imu.latest() if imu else None
        if im and im["age"] < 0.5:  # IMU yaw: + = saatin tersi -> kuzeyden saat yonu
            return {"deg": round((-im["yaw"] + args.imu_heading_offset) % 360.0, 1), "src": "imu"}
        return None

    def gnss_fix():
        """-> ((lat, lon) | None, burun yonu kuzeyden saat yonunde | None). Konum GNSS'ten; yon IMU varsa
        fuzyondan (GNSS yonu sicrarsa reddedilir, kesilirse hata 5°'yi gecene kadar IMU ile surer)."""
        g = gnss.latest() if gnss else None
        p = g["pos"] if g else None
        pos = (p["lat"], p["lon"]) if p and p["type"] != "NONE" else None
        if fusion:
            return pos, fusion.heading()
        h = gnss_bow_hdg(g)
        return pos, (h["heading"] if h else None)

    mission = Mission()
    slog = None             # SurveyLog: gorevin olcum kaydi (Pi'de kalici CSV)
    mission_block = ""      # joystick/hata sonrasi: istemci 'run' kapatip acana kadar bekle
    mission_was_running = False

    def load_mission(data):
        """{"type":"mission_def","id","lines":[[[lat,lon],[lat,lon]],...],"sample_m","cruise"}"""
        nonlocal slog, mission_block
        try:
            m = json.loads(data)
            mid = re.sub(r"[^A-Za-z0-9_-]", "", str(m["id"]))[:64]
            if mid == mission.id:
                return  # ayni gorev tekrar geldi (istemci onay gorene kadar yolluyor)
            lines = [[(float(p[0]), float(p[1])), (float(q[0]), float(q[1]))] for p, q in m["lines"]]
            sample_m, cruise = float(m["sample_m"]), float(m["cruise"])
            if not (mid and 0 < len(lines) <= 2000 and 0.2 <= sample_m <= 100 and 0 < cruise <= 1):
                raise ValueError("gecersiz gorev")
            # engel dolanma parcalari: rec False (olcum yok); lane: parcanin ait oldugu tarama hatti
            rec = [bool(r) for r in m["rec"]] if "rec" in m else None
            lanes = [int(x) for x in m["lane"]] if "lane" in m else None
        except (ValueError, KeyError, TypeError) as e:
            print(f"[boat] gorev reddedildi: {e}", flush=True)
            return
        if slog:
            slog.close()
        mission.load(mid, lines, sample_m, cruise, rec=rec, lanes=lanes)
        slog = SurveyLog(SURVEY_DIR, mid, sample_m)
        mission_block = ""
        n_turn = sum(mission.turn_seg)
        n_detour = sum(1 for r in mission.rec if not r) - n_turn
        print(f"[boat] GOREV yuklendi {mid}: {len(lines)} parca ({n_turn} donus, {n_detour} engel dolanma), "
              f"olcum {sample_m} m, "
              f"gaz %{cruise * 100:.0f} -> {slog.path}", flush=True)

    obstacles = Obstacles()
    obstacle_note = ""

    clock = ClockSync()
    foreign_seen = set()    # armliyken yok sayilan istemciler (log'a bir kez yazilir)
    cmd, client, last_rx = None, None, -1e9
    armed, note = False, ""
    disarm_seen = False  # arm icin once bu istemciden DISARM gorulmeli
    left_us = right_us = args.neutral_us
    last_loop = last_status = time.monotonic()
    print(f"[boat] UDP {args.port} dinleniyor, mod={out.mode}, limit={limit:.0%}, "
          f"ters: sol={args.reverse_left} sag={args.reverse_right}", flush=True)

    try:
        while True:
            try:
                data, addr = sock.recvfrom(65535)  # gorev tanimi buyuk olabilir
                # 2026-12-04 hata: ikinci bir istemci (iki acik arayuz, durum sorgusu) tek paketle kontrolu
                # aliyordu; armli degilse tekne aninda DISARM oluyor, "once DISARM" bekliyordu. Tekne armliyken
                # ve mevcut istemci konusurken baska adresten gelen her paket yok sayilir.
                if armed and client is not None and addr != client and time.monotonic() - last_rx < args.timeout:
                    if addr not in foreign_seen:
                        foreign_seen.add(addr)
                        print(f"[boat] yok sayildi: {addr[0]}:{addr[1]} (tekne armli, istemci "
                              f"{client[0]}:{client[1]})", flush=True)
                    continue
                if b'"mission_def"' in data[:40]:
                    load_mission(data)
                    continue
                if b'"obstacles_def"' in data[:40]:
                    try:
                        ok = obstacles.load(json.loads(data))
                    except ValueError:
                        ok = False
                    print(f"[boat] engeller {'yuklendi' if ok else 'REDDEDILDI'}: {len(obstacles.items)}",
                          flush=True)
                    continue
                new = parse_cmd(data)
                if new and (cmd is None or new["sid"] != cmd["sid"] or new["seq"] > cmd["seq"]):
                    if client != addr:
                        print(f"[boat] istemci: {addr[0]}:{addr[1]}", flush=True)
                    if cmd is None or new["sid"] != cmd["sid"]:
                        disarm_seen = False
                    cmd, client, last_rx = new, addr, time.monotonic()
            except socket.timeout:
                pass
            except (ConnectionResetError, ConnectionRefusedError):
                pass  # Windows benzetiminde kapanan istemciye durum yollaninca gelir; kontrol dongusu surmeli

            now = time.monotonic()
            if now - last_loop < 1.0 / LOOP_HZ:
                continue
            dt, last_loop = now - last_loop, now
            link_ok = now - last_rx < args.timeout
            update_fusion(now)  # her dongude (50 Hz): IMU ile ilerlet, yeni GNSS yonuyle duzelt
            if gnss and clock.due(now):  # Pi saati (RTC yok) GNSS'e esitlenir; donguyu bekletmez
                clock.maybe_sync(gnss.latest(), now)

            if not link_ok:
                disarm_seen = False
            elif cmd and not cmd["arm"]:
                disarm_seen = True

            want_arm = bool(cmd and cmd["arm"] and link_ok)
            if not want_arm:
                if armed:
                    print("[boat] DISARMED" + ("" if link_ok else " (baglanti koptu)"), flush=True)
                armed = False
                note = "" if link_ok else "baglanti yok"
            elif not armed:
                if not disarm_seen:
                    note = "once DISARM, sonra tekrar ARM"
                elif abs(cmd["thr"]) < 0.05 and abs(cmd["yaw"]) < 0.05:
                    armed, note = True, ""
                    print("[boat] ARMED", flush=True)
                else:
                    note = "arm icin joystick ortada olmali"

            thr_cmd = cmd["thr"] if cmd else 0.0
            yaw_cmd = cmd["yaw"] if cmd else 0.0

            # --- gorev (alan taramasi) ---
            mreq = cmd["mission"] if (cmd and armed) else None
            # devam noktasi secimi: yalniz gorev yurumuyorken, her istek bir kez (istemci onay gorene dek yollar)
            fr = cmd["mission"]["from"] if (cmd and cmd["mission"]) else None
            if (fr and not mission_was_running and cmd["mission"]["id"] == mission.id
                    and fr[2] != mission.from_id):
                why = mission.jump(fr[0], fr[1], fr[2])
                mission.from_id = fr[2]  # reddedilse de bir kez; sonuc durum metninde
                if why:
                    mission.state = f"devam noktası reddedildi: {why}"
                else:
                    mission_block = ""
                print(f"[boat] GOREV devam noktasi: parca {fr[0] + 1}, {fr[1]:.1f} m: {why or 'tamam'}", flush=True)
            if mreq and not mreq["run"]:
                mission_block = ""                     # istemci 'run'u kapatti: engel/hata sifirlanir
                if mission.fault:
                    mission.fault, mission.state = "", "duraklatıldı (hata sonrası)"
            run_mission = bool(mreq and mreq["run"] and mreq["id"] == mission.id and not mission.done
                               and not mission.fault and not mission_block)
            if run_mission and (abs(cmd["thr"]) > 0.05 or abs(cmd["yaw"]) > 0.05):
                mission_block, run_mission = "joystick ile duraklatıldı", False
            if run_mission and not mission_was_running:
                # 2026-12-04 hata: yon tutma (elle, H) bir hataya dustuyse hc.fault kaliyordu; gorevi baslatmak /
                # Devam her seferinde aninda "durdu" ile bitiyordu, ancak DISARM temizliyordu
                hc.reset()
            if mission_was_running and not run_mission:
                why = mission_block or ("duraklatıldı" if armed else "duraklatıldı (disarm / bağlantı)")
                mission.pause(why if not mission.fault else mission.state)
                hc.reset()
                print(f"[boat] GOREV durdu: {mission.fault or mission.state}", flush=True)
            mission_was_running = run_mission

            nav_req = cmd["nav"] if (cmd and armed and not run_mission) else None
            if nav.active and nav_req is None:
                nav.cancel("durduruldu" if armed else "durduruldu (disarm / bağlantı)")
                hc.reset()
            if nav_req and nav_req["id"] != nav.target_id:
                pos, _ = gnss_fix()
                why = nav.start(nav_req["id"], nav_req["lat"], nav_req["lon"], pos, nav_req["cruise"])
                print(f"[boat] GIT {nav_req['lat']:.7f},{nav_req['lon']:.7f}: {why or 'basladi'}", flush=True)
                hc.reset()
            if nav.active and (abs(cmd["thr"]) > 0.05 or abs(cmd["yaw"]) > 0.05):
                nav.cancel("iptal: joystick ile elle sürüşe geçildi")
                hc.reset()

            # --- engel emniyeti: otonom gidiste bir engelin ic halkasina girildiyse gaz kes ---
            if (run_mission or nav.active) and obstacles.items:
                hit = obstacles.hit(gnss_fix()[0])
                if hit:
                    k, d = hit
                    obstacle_note = f"engel {k} bölgesine girildi ({d:.1f} m) · elle dışarı çıkar, sonra Devam"
                    print(f"[boat] DUR: {obstacle_note}", flush=True)
                    if run_mission:
                        mission._fail(obstacle_note, hc)
                        run_mission = mission_was_running = False
                        mission.pause(mission.state)
                    if nav.active:
                        nav.cancel(f"durdu: engel {k} bölgesine girildi")
                        hc.reset()
                    thr_cmd = yaw_cmd = 0.0
            elif obstacle_note and not (cmd and cmd["mission"] and cmd["mission"]["run"]):
                obstacle_note = ""

            if run_mission:
                pos, heading = gnss_fix()
                im = imu.latest() if imu else None
                rate = -im["gz"] if im and im["age"] < 0.3 else None
                thr_cmd, yaw_cmd = mission.step(pos, heading, rate, dt, hc)
                if mission.on_survey_line and pos is not None and slog:
                    g = gnss.latest() if gnss else None
                    slog.maybe_record(pos, depth.latest() if depth else None, im, heading,
                                      (g or {}).get("pos") or {}, mission.lane_no)
                if mission.done or mission.fault:
                    print(f"[boat] GOREV: {mission.fault or mission.state}", flush=True)
                hh = {"state": "görev"}
            elif nav.active:
                pos, heading = gnss_fix()
                im = imu.latest() if imu else None
                rate = -im["gz"] if im and im["age"] < 0.3 else None
                thr_cmd, yaw_cmd = nav.step(pos, heading, rate, dt, hc)
                if not nav.active:
                    print(f"[boat] GIT bitti: {nav.state}", flush=True)
                hh = {"state": "otomatik"}
            elif not (armed and cmd["hh"]):
                hc.reset()
                hh = {"state": "kapali" if not (cmd and cmd["hh"]) else "bekliyor"}
            elif hc.fault:
                yaw_cmd, hh = 0.0, {"state": "hata", "fault": hc.fault}
            else:
                im = imu.latest() if imu else None
                if im and im["age"] < 0.3:
                    # IMU: + = saatin tersi (Z yukari); yon tutma + = saga/saat yonu bekliyor
                    yaw_cmd, r_des = hc.step(cmd["yaw"], -im["gyaw"], -im["gz"], dt)
                    if hc.fault:
                        print(f"[boat] YON TUTMA DURDU: {hc.fault}", flush=True)
                    hh = {"state": "hata" if hc.fault else "acik", "fault": hc.fault,
                          "target": None if hc.target is None else round(hc.target, 1),
                          "heading": round(-im["gyaw"], 1), "rate": round(-im["gz"], 1),
                          "rate_des": round(r_des, 1)}
                else:
                    hc.reset()  # IMU yoksa dogrudan moda dus
                    hh = {"state": "imu yok"}

            if armed:
                tl, tr = mix(thr_cmd, yaw_cmd)
                left = ramp_l.step(tl * limit, dt, now)
                right = ramp_r.step(tr * limit, dt, now)
            else:
                ramp_l.reset()
                ramp_r.reset()
                left = right = 0.0
            left_us, right_us = us(left, args.reverse_left), us(right, args.reverse_right)
            out.write(left_us, right_us)

            if client and now - last_status >= 1.0 / STATUS_HZ:
                last_status = now
                status = {
                    "seq": cmd["seq"] if cmd else 0,
                    "armed": armed,
                    "link": link_ok,
                    "mode": out.mode,
                    "limit": limit,
                    "left_us": left_us,
                    "right_us": right_us,
                    "note": note,
                    "hh": hh,
                    "nav": dict(nav.info, active=nav.active, offset=args.gnss_heading_offset),
                    "heading": bow_heading(),
                    "fusion": fusion.info(now) if fusion else None,
                    "obstacles": dict(obstacles.info(), note=obstacle_note),
                    "mission": dict(mission.info(), running=run_mission, block=mission_block,
                                    guide=getattr(mission, "last", None) if run_mission else None),
                    "survey": {"id": mission.id, "count": slog.count, "no_depth": slog.no_depth,
                               "recent": slog.recent} if slog else None,
                }
                if imu:
                    status["imu"] = {k: round(v, 2) if isinstance(v, float) else v
                                     for k, v in imu.latest().items()}
                if depth:
                    status["depth"] = depth.latest()
                if gnss:
                    status["gnss"] = gnss.latest()
                if rtcm:
                    status["rtk"] = dict(rtcm.latest(), written=gnss.written, werr=gnss.write_errors)
                try:
                    sock.sendto(json.dumps(status).encode(), client)
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        ignore_signals()
        out.close()
        if slog:
            slog.close()
        if imu:
            imu.stop()


def ignore_signals():
    """Kapanis sirasinda ikinci bir Ctrl+C/SIGTERM notre alma isini yarida kesmesin."""
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGINT, signal.SIG_IGN)


if __name__ == "__main__":
    main()
