#!/usr/bin/env python3
"""RTSP の映像を窓に映す。いちばん新しい画像だけを出す。front.sh が開く。使い方: front_window.py <URL> [x y 幅]

窓を閉じると終わる。映像が GONE 秒とぎれたとき（始めは WAIT 秒来ないとき）も終わる。配信を止めたあとに窓だけ残さないため。
"""
import os
import sys
import threading
import time

os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay"
import cv2
import gi
gi.require_version("Gdk", "3.0")
gi.require_version("Gtk", "3.0")
from gi.repository import Gdk, GdkPixbuf, GLib, Gtk

GONE, WAIT = 30, 600
TITLE = "フロントカメラ（RTSP）"
latest, stamp = None, time.time()


def read(url):
    global latest, stamp
    while True:
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000, cv2.CAP_PROP_READ_TIMEOUT_MSEC, 5000,
                                                     cv2.CAP_PROP_N_THREADS, 1])
        while cap.isOpened():
            ok, img = cap.read()
            if not ok:
                break
            latest, stamp = img, time.time()
        cap.release()
        time.sleep(1)


url = sys.argv[1]
x, y, width = (int(v) for v in sys.argv[2:5]) if len(sys.argv) > 4 else (2600, 40, 1200)
cv2.setNumThreads(1)
win, area, shown = Gtk.Window(title=TITLE), Gtk.DrawingArea(), None
win.set_focus_on_map(False)                      # 開いたときに、打っている途中の端末から入力先を奪わない
win.add(area)


def draw(widget, cr):
    """縦横の比を保って、窓いっぱいに描く。"""
    if shown is None:
        return
    h, w = shown.shape[:2]
    aw, ah = widget.get_allocated_width(), widget.get_allocated_height()
    k = min(aw / w, ah / h)
    cr.translate((aw - w * k) / 2, (ah - h * k) / 2)
    cr.scale(k, k)
    pix = GdkPixbuf.Pixbuf.new_from_bytes(GLib.Bytes.new(shown.tobytes()), GdkPixbuf.Colorspace.RGB, False, 8, w, h, w * 3)
    Gdk.cairo_set_source_pixbuf(cr, pix, 0, 0)
    cr.paint()


def update():
    global shown, seen
    if time.time() - stamp > (WAIT if latest is None else GONE):
        os._exit(0)
    if latest is not seen:
        seen, first = latest, seen is None
        shown = cv2.cvtColor(seen, cv2.COLOR_BGR2RGB)
        if first:                                # 映像が来るまで、窓は開かない
            win.set_default_size(width, width * shown.shape[0] // shown.shape[1])
            win.move(x, y)
            win.show_all()
        area.queue_draw()
    return True


seen = None
area.connect("draw", draw)
win.connect("destroy", lambda _: os._exit(0))
threading.Thread(target=read, args=(url,), daemon=True).start()
GLib.timeout_add(30, update)
Gtk.main()
