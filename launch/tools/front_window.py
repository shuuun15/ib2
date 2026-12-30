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
threading.Thread(target=read, args=(url,), daemon=True).start()
shown = None
while time.time() - stamp < (WAIT if latest is None else GONE):
    if latest is None:                           # 映像が来るまで、窓は開かない
        time.sleep(0.2)
        continue
    if shown is None:
        cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(TITLE, width, width * latest.shape[0] // latest.shape[1])
        cv2.moveWindow(TITLE, x, y)
    if latest is not shown:
        shown = latest
        cv2.imshow(TITLE, shown)
    cv2.waitKey(30)
    if cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
        break
os._exit(0)
