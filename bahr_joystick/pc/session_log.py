"""Arayuz oturum kaydi: her calistirmada logs/sessions/<YYYYMMDD-HHMMSS>/ altina yazar.

  meta.json        oturum bilgisi (Pi adresi, harita, baslangic)
  telemetry.csv    Pi'den gelen her durum paketi icin bir satir (~10 Hz): komut, motor, GNSS, IMU, derinlik,
                   yon tutma, git, gorev alanlari. Analiz icin (Excel/pandas) duz sutunlar.
  events.csv       olaylar: kullanicinin yaptiklari (ARM, DISARM nedeni, RTL, ev noktasi, gorev planla/baslat...)
                   ve Pi'de degisenler (baglanti, armed, uyari, fix turu, nav/gorev durumu, hatalar)
  status.jsonl.gz  ham durum paketleri (sonradan baska alan gerekirse)

Olaylarin cogu durum farkindan cikarilir (onceki tick'e gore ne degisti); boylece arayuzun her yerine
kanca gerekmez. Diske yazilamazsa kayit kapanir, arayuz calismaya devam eder.
"""
import csv
import gzip
import json
import os
import time

TELEMETRY_FIELDS = (
    "pc_unix", "gnss_unix", "link_hz",
    "cmd_arm", "cmd_thr", "cmd_yaw", "cmd_hh", "drive_mode",
    "armed", "note", "left_us", "right_us",
    "fix", "sats", "lat", "lon", "hgt", "pos_std",
    "gnss_hdg", "gnss_hdg_type", "gnss_hdg_std", "bow_hdg", "hdg_src",
    "imu_yaw", "imu_pitch", "imu_roll", "imu_gz", "imu_age",
    "depth", "depth_age", "water_temp",
    "hh_state", "hh_target", "hh_rate", "hh_rate_des", "hh_fault",
    "nav_active", "nav_state", "nav_dist", "nav_bearing", "nav_err", "nav_thr",
    "mission_id", "mission_state", "mission_running", "mission_line", "mission_on_line", "mission_fault",
    "guide_along", "guide_left", "guide_want", "guide_err",
    "survey_count", "survey_no_depth",
    # yon fuzyonu (GNSS+IMU): tahmini hata, ogrenilen IMU kaymasi, son GNSS duzeltmesinden beri gecen sure
    "fus_std", "fus_valid", "fus_bias", "fus_gnss_age", "fus_rejects", "fus_reinits", "gnss_hdg_age",
)
EVENT_FIELDS = ("pc_time", "pc_unix", "source", "kind", "detail")


def _r(v, n):
    return round(v, n) if isinstance(v, (int, float)) and not isinstance(v, bool) else v


def flatten(st, ctx):
    """Durum paketi + arayuz baglami -> telemetry.csv satiri (dict)."""
    g = st.get("gnss") or {}
    p, h = g.get("pos") or {}, g.get("hdg") or {}
    hd = st.get("heading") or {}
    i = st.get("imu") or {}
    d = st.get("depth") or {}
    hh = st.get("hh") or {}
    nav = st.get("nav") or {}
    m = st.get("mission") or {}
    gd = m.get("guide") or {}
    sv = st.get("survey") or {}
    fu = st.get("fusion") or {}
    std = max(p.get("lat_std") or 0, p.get("lon_std") or 0) if p else None
    return {
        "pc_unix": round(ctx["pc_unix"], 3), "gnss_unix": p.get("gps_unix"), "link_hz": ctx.get("link_hz"),
        "cmd_arm": int(bool(ctx.get("cmd_arm"))), "cmd_thr": _r(ctx.get("cmd_thr"), 3),
        "cmd_yaw": _r(ctx.get("cmd_yaw"), 3), "cmd_hh": int(bool(ctx.get("cmd_hh"))),
        "drive_mode": ctx.get("drive_mode"),
        "armed": int(bool(st.get("armed"))), "note": st.get("note") or "",
        "left_us": st.get("left_us"), "right_us": st.get("right_us"),
        "fix": p.get("type"), "sats": p.get("sats_used"), "lat": _r(p.get("lat"), 8), "lon": _r(p.get("lon"), 8),
        "hgt": _r(p.get("hgt"), 3), "pos_std": _r(std, 3),
        "gnss_hdg": _r(h.get("heading"), 2), "gnss_hdg_type": h.get("type"), "gnss_hdg_std": _r(h.get("hdg_std"), 2),
        "bow_hdg": _r(hd.get("deg"), 2), "hdg_src": hd.get("src"),
        "imu_yaw": i.get("yaw"), "imu_pitch": i.get("pitch"), "imu_roll": i.get("roll"), "imu_gz": i.get("gz"),
        "imu_age": i.get("age"),
        "depth": d.get("depth"), "depth_age": _r(d.get("depth_age"), 2), "water_temp": d.get("temp"),
        "hh_state": hh.get("state"), "hh_target": _r(hh.get("target"), 2), "hh_rate": _r(hh.get("rate"), 2),
        "hh_rate_des": _r(hh.get("rate_des"), 2), "hh_fault": hh.get("fault"),
        "nav_active": int(bool(nav.get("active"))), "nav_state": nav.get("state"), "nav_dist": _r(nav.get("dist"), 2),
        "nav_bearing": _r(nav.get("bearing"), 1), "nav_err": _r(nav.get("err"), 1), "nav_thr": _r(nav.get("thr"), 3),
        "mission_id": m.get("id"), "mission_state": m.get("state"), "mission_running": int(bool(m.get("running"))),
        "mission_line": m.get("line"), "mission_on_line": int(bool(m.get("on_line"))), "mission_fault": m.get("fault"),
        "guide_along": gd.get("along"), "guide_left": gd.get("left"), "guide_want": gd.get("want"),
        "guide_err": gd.get("err"),
        "survey_count": sv.get("count"), "survey_no_depth": sv.get("no_depth"),
        "fus_std": fu.get("std"), "fus_valid": None if not fu else int(bool(fu.get("valid"))),
        "fus_bias": fu.get("bias"), "fus_gnss_age": fu.get("gnss_age"), "fus_rejects": fu.get("rejects"),
        "fus_reinits": fu.get("reinits"), "gnss_hdg_age": h.get("age"),
    }


def pi_signature(st):
    """Pi durumunda olay sayilan alanlar (bunlar degisince events.csv'ye yazilir)."""
    if not st:
        return {"link": False}
    g = st.get("gnss") or {}
    p, h = g.get("pos") or {}, g.get("hdg") or {}
    hh = st.get("hh") or {}
    nav = st.get("nav") or {}
    m = st.get("mission") or {}
    d = st.get("depth") or {}
    return {
        "link": True, "armed": bool(st.get("armed")), "note": st.get("note") or "",
        "gnss_link": g.get("link"), "fix": p.get("type"), "hdg_fix": h.get("type"),
        "hdg_src": (st.get("heading") or {}).get("src"),
        "fusion_valid": (st.get("fusion") or {}).get("valid"),
        "fusion_reinits": (st.get("fusion") or {}).get("reinits"),
        "depth_link": d.get("link"), "depth_found": d.get("depth") is not None,
        "hh": hh.get("state"), "hh_fault": hh.get("fault"),
        "nav": (nav.get("active"), nav.get("state")),
        "mission": (m.get("id"), m.get("state"), m.get("line"), m.get("running")), "mission_fault": m.get("fault"),
        "mission_block": m.get("block"),
    }


class SessionLog:
    def __init__(self, root_dir, meta, clock=time.time):
        self.clock = clock
        t = clock()
        self.id = time.strftime("%Y%m%d-%H%M%S", time.localtime(t))
        self.dir = os.path.join(root_dir, self.id)
        n = 1
        while os.path.exists(self.dir):  # ayni saniyede ikinci acilis
            n += 1
            self.dir = os.path.join(root_dir, f"{self.id}-{n}")
        os.makedirs(self.dir)
        self.ok, self.error, self._closed = True, "", False
        with open(os.path.join(self.dir, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(dict(meta, start_unix=round(t, 3), start_local=time.strftime("%Y-%m-%d %H:%M:%S",
                                                                                     time.localtime(t))),
                      f, ensure_ascii=False, indent=2)
        self._tf = open(os.path.join(self.dir, "telemetry.csv"), "w", newline="", encoding="utf-8")
        self._tw = csv.DictWriter(self._tf, fieldnames=TELEMETRY_FIELDS)
        self._tw.writeheader()
        self._ef = open(os.path.join(self.dir, "events.csv"), "w", newline="", encoding="utf-8")
        self._ew = csv.writer(self._ef)
        self._ew.writerow(EVENT_FIELDS)
        self._raw = gzip.open(os.path.join(self.dir, "status.jsonl.gz"), "wt", encoding="utf-8")
        self._last_flush = 0.0
        self._pi_sig = None
        self._gui_sig = None
        self.rows = 0
        self.event("gui", "oturum_basladi", meta)

    def _guard(self, fn):
        if not self.ok:
            return
        try:
            fn()
        except Exception as e:  # disk dolu, cikarildi, beklenmeyen alan...: kaydi kapat, arayuz surmeli
            self.ok, self.error = False, f"{type(e).__name__}: {e}"

    def event(self, source, kind, detail=None):
        t = self.clock()

        def w():
            self._ew.writerow((time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}",
                               round(t, 3), source, kind,
                               "" if detail is None else json.dumps(detail, ensure_ascii=False, default=str)))
        self._guard(w)

    def status(self, st, ctx):
        """Yeni bir durum paketi geldiginde cagrilir."""
        ctx = dict(ctx, pc_unix=self.clock())

        def w():
            self._tw.writerow(flatten(st, ctx))
            self._raw.write(json.dumps({"pc_unix": round(ctx["pc_unix"], 3), "st": st}, separators=(",", ":")) + "\n")
            self.rows += 1
        self._guard(w)

    def watch_pi(self, st):
        """Pi durumundaki degisiklikleri olay olarak yaz (st None = baglanti yok)."""
        sig = pi_signature(st)
        old, self._pi_sig = self._pi_sig, sig
        if old is None:
            self.event("pi", "ilk_durum", sig)
            return
        if old.get("link") != sig["link"]:  # baglandi/koptu: tek olay, o anki tum durumla
            self.event("pi", "baglandi" if sig["link"] else "baglanti_koptu", sig if sig["link"] else None)
            return
        for k, v in sig.items():
            if old.get(k) != v:
                self.event("pi", k, {"once": old.get(k), "simdi": v})

    def watch_gui(self, sig):
        """Arayuz durumundaki degisiklikler (ARM istegi, yon tutma, hedef, RTL, gorev...)."""
        old, self._gui_sig = self._gui_sig, dict(sig)
        if old is None:
            return
        for k, v in sig.items():
            if old.get(k) != v:
                self.event("gui", k, {"once": old.get(k), "simdi": v})

    def tick(self):
        """Saniyede bir diske bosalt (cokmede en fazla ~1 sn kaybolur)."""
        t = self.clock()
        if t - self._last_flush < 1.0:
            return
        self._last_flush = t

        def w():
            self._tf.flush()
            self._ef.flush()
            self._raw.flush()
        self._guard(w)

    def close(self):
        if self._closed:
            return
        self.event("gui", "oturum_bitti", {"telemetri_satiri": self.rows})
        for f in (self._tf, self._ef, self._raw):  # hata sonrasi da dosyalari birak
            try:
                f.close()
            except Exception:
                pass
        self.ok, self._closed = False, True
