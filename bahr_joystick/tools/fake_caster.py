"""Sahte NTRIP caster: RTK kartini ve PC->Pi iletimini sahada denemeden once sinamak icin.

    py tools/fake_caster.py                 # 127.0.0.1:2101, mount TEST, v1 (ICY 200 OK)
    py tools/fake_caster.py --v2            # HTTP/1.1 200 + chunked govde

Arayuzde: Sunucu 127.0.0.1, Port 2101, Mount point TEST; kullanici adi / sifre bos
ya da herhangi bir sey (bu sahte caster kimlik denetlemez). Saniyede bir 1005 + 1074 +
1084 + 1094 + 1124 benzeri, CRC'si dogru ama icerigi anlamsiz cerceveler yollar
(gercek alicida RTK vermez; yalnizca iletim zincirini sinar). Gelen GGA satirlarini basar.
"""
import argparse
import os
import random
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pi"))
from rtcm3 import make_frame  # noqa: E402


def fake_frames(rng):
    out = []
    for t, n in ((1005, 19), (1074, 180), (1084, 150), (1094, 160), (1124, 140)):
        body = bytes([(t >> 4) & 0xFF, (t & 0x0F) << 4]) + rng.randbytes(n - 2)
        out.append(make_frame(body))
    return b"".join(out)


def chunk(data):
    return f"{len(data):X}\r\n".encode() + data + b"\r\n"


def serve(conn, addr, mount, v2, quiet=False, interval=1.0):
    rng = random.Random(1)
    with conn:
        conn.settimeout(5)
        req = b""
        while b"\r\n\r\n" not in req:
            d = conn.recv(1024)
            if not d:
                return
            req += d
        first = req.split(b"\r\n", 1)[0].decode("ascii", "replace")
        if not quiet:
            print(f"[caster] {addr[0]}: {first}", flush=True)
        if first.split(" ")[1:2] != [f"/{mount}"]:
            conn.sendall(b"SOURCETABLE 200 OK\r\nContent-Type: text/plain\r\n\r\nSTR;" + mount.encode() +
                         b";\r\nENDSOURCETABLE\r\n")
            return
        if v2:
            conn.sendall(b"HTTP/1.1 200 OK\r\nNtrip-Version: Ntrip/2.0\r\nContent-Type: gnss/data\r\n"
                         b"Transfer-Encoding: chunked\r\n\r\n")
        else:
            conn.sendall(b"ICY 200 OK\r\n\r\n")
        conn.settimeout(0.05)
        while True:
            data = fake_frames(rng)
            try:
                conn.sendall(chunk(data) if v2 else data)
            except OSError:
                return
            end = time.monotonic() + interval
            while time.monotonic() < end:
                try:
                    g = conn.recv(512)
                    if not g:
                        return
                    if not quiet:
                        print(f"[caster] GGA: {g.decode('ascii', 'replace').strip()}", flush=True)
                except socket.timeout:
                    pass
                except OSError:
                    return


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2101)
    ap.add_argument("--mount", default="TEST")
    ap.add_argument("--v2", action="store_true")
    args = ap.parse_args(argv)
    srv = socket.create_server((args.host, args.port))
    print(f"[caster] {args.host}:{args.port}/{args.mount} ({'v2' if args.v2 else 'v1'}) dinleniyor", flush=True)
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=serve, args=(conn, addr, args.mount, args.v2), daemon=True).start()


if __name__ == "__main__":
    main()
