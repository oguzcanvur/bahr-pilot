"""Yon fuzyonunu kayitli bir oturumla yeniden oynat: arayuzun status.jsonl.gz ham paketlerindeki IMU (gyaw, resets,
age) ve GNSS yonu (HEADINGA) heading_fusion.HeadingFusion'a sirayla verilir.

Olculenler (GNSS yonu RTK FIX olan anlarda): fuzyon ile GNSS burun yonu farki, reddedilen olcum, yeniden baslatma,
gecersiz kalinan sure, ve fark > 5° olan sure.

kullanim: py tools/replay_fusion.py logs/sessions/20261205-144809 [--offset -180]
"""
import argparse
import gzip
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pi"))
from heading_fusion import HeadingFusion, wrap180  # noqa: E402


def load(session):
    pk = []
    f = gzip.open(os.path.join(session, "status.jsonl.gz"), "rt", encoding="utf-8")
    try:
        for line in f:
            try:
                pk.append(json.loads(line))
            except ValueError:
                break
    except EOFError:  # dosya hala yaziliyor (arayuz acik)
        pass
    return pk


def replay(pk, fusion, offset=-180.0, verbose=False):
    hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t))  # noqa: E731
    stats = {"n_fix": 0, "err": [], "bad5": 0.0, "invalid": 0.0, "events": []}
    last_t, last_ev, last_valid = None, "", None
    for p in pk:
        t, st = p["pc_unix"], p["st"]
        imu = st.get("imu")
        h = (st.get("gnss") or {}).get("hdg")
        bow = None
        if h and h.get("type") not in (None, "NONE") and h.get("heading") is not None:
            bow = dict(h, heading=(h["heading"] + offset) % 360.0)
        fusion.step(t, imu, bow)
        dt = 0.0 if last_t is None else min(1.0, t - last_t)
        last_t = t
        if not fusion.valid:
            stats["invalid"] += dt
        if fusion.valid != last_valid:
            stats["events"].append((hm(t), "gecerli" if fusion.valid else "GECERSIZ"))
            last_valid = fusion.valid
        if fusion.last_event and fusion.last_event != last_ev:
            stats["events"].append((hm(t), fusion.last_event))
            last_ev = fusion.last_event
        if bow and h.get("type") in ("NARROW_INT", "L1_INT", "WIDE_INT") and fusion.psi is not None:
            e = abs(wrap180(fusion.psi - bow["heading"]))
            stats["n_fix"] += 1
            stats["err"].append(e)
            if e > 5:
                stats["bad5"] += dt
    e = sorted(stats["err"])
    stats["p50"] = e[len(e) // 2] if e else float("nan")
    stats["p95"] = e[int(len(e) * 0.95)] if e else float("nan")
    stats["max"] = e[-1] if e else float("nan")
    stats["rejects"], stats["reinits"] = fusion.rejects, fusion.reinits
    return stats


def report(name, s):
    print(f"{name}: RTK FIX'te fark medyan {s['p50']:.2f}° p95 {s['p95']:.2f}° en cok {s['max']:.0f}° · "
          f">5° sure {s['bad5']:.0f} s · gecersiz {s['invalid']:.0f} s · red {s['rejects']} · yeniden {s['reinits']}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--offset", type=float, default=-180.0)
    ap.add_argument("--events", action="store_true")
    a = ap.parse_args()
    pk = load(a.session)
    print(f"{len(pk)} paket")
    s = replay(pk, HeadingFusion(), a.offset)
    report("simdiki filtre", s)
    if a.events:
        for ev in s["events"]:
            print("  ", *ev)
