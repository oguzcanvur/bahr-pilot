"""RTCM3 cerceveleme ve CRC-24Q (saf mantik: soket/seri port yok, PC ve Pi ortak kullanir).

Cerceve:  0xD3 | 6 bit 0 + 10 bit uzunluk (N) | N bayt veri | 3 bayt CRC-24Q
Mesaj tipi verinin ilk 12 bitidir (or. 1005 istasyon, 1074/1084/1094/1124 MSM4).

PC'deki NTRIP istemcisi caster akisini bununla tam cercevelere boler ve UDP ile
Pi'ye yalnizca tam, CRC'si dogru cerceveler yollar; Pi bir kez daha dogrular ve
GNSS'in seri portuna yazar. Bozuk yarim bir cerceveyi aliciya yazmaktansa bir
duzeltme paketini kacirmak daha zararsiz.
"""

PREAMBLE = 0xD3
MAX_LEN = 1023  # 10 bit uzunluk alani


def _crc24q_table():
    table = []
    for i in range(256):
        c = i << 16
        for _ in range(8):
            c <<= 1
            if c & 0x1000000:
                c ^= 0x1864CFB
        table.append(c & 0xFFFFFF)
    return table


_TABLE = _crc24q_table()


def crc24q(data):
    crc = 0
    for b in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ _TABLE[(crc >> 16) ^ b]
    return crc


def make_frame(payload):
    """Veri -> tam RTCM3 cercevesi (testler ve sahte caster icin)."""
    if len(payload) > MAX_LEN:
        raise ValueError("RTCM3 verisi en fazla 1023 bayt")
    head = bytes((PREAMBLE, (len(payload) >> 8) & 0x03, len(payload) & 0xFF)) + bytes(payload)
    return head + crc24q(head).to_bytes(3, "big")


def msg_type(frame):
    """Cercevedeki mesaj tipi (ilk 12 bit); veri 2 bayttan kisaysa None."""
    if len(frame) < 3 + 2 + 3:
        return None
    return (frame[3] << 4) | (frame[4] >> 4)


class Rtcm3Framer:
    """Parca parca gelen bayt akisini tam RTCM3 cercevelerine boler.

    feed(data) -> [cerceve, ...]. Cerceve disi (or. caster'in araya kattigi
    metin) ya da CRC'si tutmayan baytlar atlanir ve `skipped` / `bad` sayilir.
    """

    def __init__(self):
        self._buf = bytearray()
        self.frames = 0
        self.bad = 0       # CRC tutmayan cerceve adayi
        self.skipped = 0   # senkron ararken atlanan bayt

    def reset(self):
        self._buf.clear()

    def feed(self, data):
        self._buf += data
        out = []
        buf = self._buf
        while True:
            i = buf.find(bytes((PREAMBLE,)))
            if i < 0:
                self.skipped += len(buf)
                buf.clear()
                break
            if i:
                self.skipped += i
                del buf[:i]
            if len(buf) < 3:
                break
            if buf[1] & 0xFC:  # uzunlugun ustundeki 6 bit sifir olmali: sahte senkron
                self.skipped += 1
                del buf[:1]
                continue
            n = ((buf[1] & 0x03) << 8) | buf[2]
            total = 3 + n + 3
            if len(buf) < total:
                break
            frame = bytes(buf[:total])
            if crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big"):
                out.append(frame)
                self.frames += 1
                del buf[:total]
            else:  # bu 0xD3 gercek baslangic degilmis: bir bayt kaydir, yeniden ara
                self.bad += 1
                del buf[:1]
        return out


def pack_datagrams(frames, limit=1400):
    """Cerceveleri UDP paketlerine doldurur; hicbir cerceve iki pakete bolunmez
    (en buyuk cerceve 1029 bayt < limit). Kayip bir paket yalnizca kendi cercevelerini goturur."""
    out, cur = [], bytearray()
    for f in frames:
        if cur and len(cur) + len(f) > limit:
            out.append(bytes(cur))
            cur = bytearray()
        cur += f
    if cur:
        out.append(bytes(cur))
    return out
