"""Leaflet haritasini (WebView2) ayri bir surecte acar ve verilen Tk cercevesinin ustune oturtur.

joystick_gui.py --map leaflet tarafindan baslatilir:  leaflet_map.py <ebeveyn HWND>
  stdin  : GUI -> harita, satir basina bir JSON komut ({"cmd": "boat", ...}; bkz. web/map.html)
  stdout : harita -> GUI, satir basina bir JSON olay ({"type": "click"|"goto"|"key"|"ready"|"error", ...})
Ebeveyn pencere kapanirsa ya da stdin kapanirsa surec kendini kapatir.
"""
import json
import os
import sys
import threading
import time

import webview
import win32con
import win32gui

PARENT = int(sys.argv[1])
TITLE = f"BAHR-leaflet-{os.getpid()}"
HTML = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web", "map.html")
_out_lock = threading.Lock()


def log(msg):
    """Hata ayiklama izi (GUI stderr'i atar; elle calistirinca gorunur)."""
    try:
        sys.stderr.write(f"[leaflet_map] {msg}\n")
        sys.stderr.flush()
    except (OSError, ValueError, AttributeError):
        pass


def emit(ev):
    with _out_lock:
        try:
            sys.stdout.write(json.dumps(ev) + "\n")
            sys.stdout.flush()
        except (OSError, ValueError, AttributeError):
            os._exit(0)  # GUI kapanmis


class Api:
    def event(self, ev):
        emit(ev)


def ui_call(window, fn):
    """fn'i WebView'in (WinForms) UI is parcaciginda calistir ve bitmesini bekle. Pencere stili/sahibi
    degisikligi baska is parcacigindan yapilinca kilitleniyordu (2026-11-04)."""
    from System import Action
    window.native.Invoke(Action(fn))


def embed(window):
    """Pencereyi bul ve arayuzun ana penceresine 'sahipli' yap -> hwnd.

    Neden cocuk pencere (SetParent) degil: baska surecin penceresine cocuk olunca WebView2 surukleme
    sirasinda fare koordinatlarini harita cercevesinin pencere icindeki konumu kadar kaydiriyordu
    (2026-11-05: kose birakilinca ~392,158 px uzaga dusuyordu; NotifyParentWindowPositionChanged
    duzeltmedi). Sahipli (owned) ust pencere ekrandaki gercek yerini bilir; sahibinin hep ustunde
    durur, onunla birlikte simge durumuna kucultulur, gorev cubugunda ayri gorunmez. Konumu
    follow_parent harita cercevesinin ekran dikdortgenine esitler."""
    hwnd = 0
    for _ in range(200):
        hwnd = win32gui.FindWindow(None, TITLE)
        if hwnd:
            break
        time.sleep(0.05)
    if not hwnd:
        emit({"type": "error", "msg": "harita penceresi bulunamadı"})
        os._exit(1)
    owner = win32gui.GetAncestor(PARENT, win32con.GA_ROOT)
    log(f"found {hwnd}, owner {owner}")

    def setup():
        win32gui.SetWindowLong(hwnd, win32con.GWL_HWNDPARENT, owner)
        ex = win32gui.GetWindowLong(hwnd, win32con.GWL_EXSTYLE)
        win32gui.SetWindowLong(hwnd, win32con.GWL_EXSTYLE,
                               (ex | win32con.WS_EX_TOOLWINDOW) & ~win32con.WS_EX_APPWINDOW)
    ui_call(window, setup)
    log("owner set")
    return hwnd


def follow_parent(hwnd):
    """Haritayi harita cercevesinin ekrandaki yerine ve boyutuna tasi (pencere tasininca, boyut
    degisince); cerceve gizlenince (or. baska sekme) haritayi da gizle; arayuz kapanirsa cik."""
    last = None
    owner = win32gui.GetAncestor(PARENT, win32con.GA_ROOT)
    while True:
        if not win32gui.IsWindow(PARENT):
            os._exit(0)
        try:
            _, _, w, h = win32gui.GetClientRect(PARENT)
            px, py = win32gui.ClientToScreen(PARENT, (0, 0))
            visible = bool(win32gui.IsWindowVisible(PARENT)) and not win32gui.IsIconic(owner)
            # sahip "her zaman ustte" ise harita da olmali, yoksa sahibin altinda kalir
            topmost = bool(win32gui.GetWindowLong(owner, win32con.GWL_EXSTYLE) & win32con.WS_EX_TOPMOST)
        except win32gui.error:
            os._exit(0)
        cur = (px, py, w, h, visible, topmost)
        if cur != last:
            was_topmost = last[5] if last else False
            last = cur
            if visible and w > 0 and h > 0:
                flags = win32con.SWP_NOACTIVATE | win32con.SWP_SHOWWINDOW
                if topmost:
                    after = win32con.HWND_TOPMOST
                elif was_topmost:
                    after = win32con.HWND_NOTOPMOST
                else:  # sahipli pencere zaten sahibinin ustunde durur; baska uygulamalarin ustune cikma
                    after, flags = 0, flags | win32con.SWP_NOZORDER
                win32gui.SetWindowPos(hwnd, after, px, py, w, h, flags)
            else:
                win32gui.ShowWindow(hwnd, win32con.SW_HIDE)
        time.sleep(0.03)  # pencere surukenirken harita geride kalmasin


def main(window):
    log("main started")
    log(f"js check: {window.evaluate_js('1+1')}")
    hwnd = embed(window)
    window.show()
    log("shown")
    threading.Thread(target=follow_parent, args=(hwnd,), daemon=True).start()
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            json.loads(line)  # bozuk satiri JS'e gonderme
            window.evaluate_js(f"bahr.handle({line})")
        except Exception as e:  # tek bir komut hatasi haritayi dusurmesin
            emit({"type": "log", "msg": f"{type(e).__name__}: {e}"})
    os._exit(0)  # GUI kapandi


if __name__ == "__main__":
    log(f"start parent={PARENT}")
    # easy_drag=False: pywebview cercevesiz pencereyi varsayilan olarak her yerden surukletiyor; haritada
    # isaret surukleyince pencerenin kendisi kayiyordu (2026-11-05)
    win = webview.create_window(TITLE, url=HTML, js_api=Api(), hidden=True, frameless=True, easy_drag=False,
                                background_color="#141a22")
    webview.start(main, win, gui="edgechromium")
