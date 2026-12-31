#!/usr/bin/env python3
"""フロントカメラの画像に、競技プログラムと同じ YOLO の結果を重ね、JPEG にして ffmpeg へ渡す。front.sh がコンテナの中で動かす。

いちばん新しい画像だけを使い、間に合わない分は捨てる。ROS には画像の購読のほかに何も送らない。
同じ映像と、撮影した時刻の画像を、監視画面のために HTTP でも出す（front_web.py）。
"""
import os
import socket
import sys
import threading
import time
from urllib.parse import urlparse

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image

import front_web
from rcjp_mission import camera
from rcjp_mission.camera import join_digits, number_crop, Yolo

FPS, RATE = float(os.environ.get("FRONT_FPS", 6)), float(os.environ.get("FRONT_DETECT", 2))      # 映像と認識の、1秒あたりの上限
URL, REOPEN = os.environ.get("FRONT_URL", ""), os.environ.get("FRONT_REOPEN", "")                # 枠に出すだけ
DATA = os.path.join(os.path.dirname(camera.__file__), "..", "..", "data")      # vision.py を読むと壁の地図まで計算して始まりが遅いので、場所だけ決める
TOPIC = "/camera_main/image_raw"
WEB = 8555                                       # 監視画面のための HTTP のポート
KEEP = 10.0                                      # 写真のために画像をとっておく時間 [s]。1秒に18枚届くと約350MBになる
STALE = 3.0                                      # 画像や認識の結果が、この秒数より古ければ、止まったとみなす [s]
COLORS = [(80, 160, 255), (80, 220, 80), (0, 220, 255), (0, 0, 255), (255, 160, 60), (255, 80, 220)]      # 種類ごとの色（BGR）
# 種類の対応のさせ方。coke を番号だけ残していた版（UNTRAINED がある）と、名前で対応させる版の、どちらのイメージでも動くようにする
KINDS = {"ignore": (camera.UNTRAINED,)} if hasattr(camera, "UNTRAINED") else {"names": camera.CLASSES[:camera.UNKNOWN]}
FONT = cv2.FONT_HERSHEY_SIMPLEX


def pixels(msg):
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]


def to_jpeg(bgr, quality):
    return cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])[1].tobytes()


def master_alive():
    """ROS master につながるか。rosgraph.is_master_online は、相手が消えると長く待つことがあるので使わない"""
    at = urlparse(os.environ["ROS_MASTER_URI"])
    try:
        socket.create_connection((at.hostname, at.port), timeout=1).close()
        return True
    except OSError:
        return False


class Count:
    """1秒あたりの回数"""

    def __init__(self):
        self.n, self.t = 0, time.time()

    def rate(self):
        now, n = time.time(), self.n
        out = n / max(now - self.t, 1e-3)
        self.n, self.t = 0, now
        return out


class Front:
    def __init__(self):
        self.frame = None                        # いちばん新しい画像（届いた時刻、メッセージ）
        self.found = 0.0, []                     # 認識の結果（調べた画像が届いた時刻、[(枠, 種類の番号, 表示する文字)]）
        self.got, self.sent, self.looked = Count(), Count(), Count()
        self.link = None                         # ffmpeg へのつなぎ
        self.recent, self.live = front_web.Recent(KEEP), front_web.Live()

    def receive(self, msg):
        self.frame = time.time(), msg
        self.recent.put(self.frame[0], msg.header.stamp.to_sec(), msg)
        self.got.n += 1

    def look(self):
        find = Yolo(os.path.join(DATA, "objects.onnx"), threads=1, **KINDS)
        digits = Yolo(os.path.join(DATA, "digits.onnx"), conf=0.4, threads=1)
        last = 0.0
        while True:
            begin, frame = time.time(), self.frame
            if frame is not None and frame[0] != last:
                last, rgb, out = frame[0], pixels(frame[1]), []
                for d in find(rgb):
                    text = "%s %.2f" % (d.name, d.conf)
                    if d.name == "ctb" and not d.cut:
                        read = join_digits(digits(number_crop(rgb, d.box)))
                        if read and len(read[0][0]) >= 3:
                            text += " No." + read[0][0]
                    out.append((d.box, d.cls, text))
                self.found = last, out
                self.looked.n += 1
            time.sleep(max(0.02, begin + 1 / RATE - time.time()))

    def draw(self, frame):
        now, (came, msg) = time.time(), frame
        img = cv2.copyMakeBorder(cv2.cvtColor(pixels(msg), cv2.COLOR_RGB2BGR), 0, 48, 0, 0, cv2.BORDER_CONSTANT)
        seen, found = self.found
        for box, cls, text in found if now - seen < STALE else []:
            x1, y1, x2, y2 = (int(v) for v in box)
            y = min(max(y1, 20), 798)
            cv2.rectangle(img, (x1, y1), (x2, min(y2, 799)), COLORS[cls], 2)
            cv2.rectangle(img, (x1, y - 20), (x1 + cv2.getTextSize(text, FONT, 0.55, 1)[0][0] + 6, y), COLORS[cls], -1)
            cv2.putText(img, text, (x1 + 3, y - 5), FONT, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
        clock = "%s.%d" % (time.strftime("%H:%M:%S", time.localtime(now)), now % 1 * 10)
        age = "%.1f s ago" % (now - seen) if seen else "-"
        cv2.putText(img, "sim %.1f s   now %s   detect %s" % (msg.header.stamp.to_sec(), clock, age), (8, 818), FONT, 0.5, (255,) * 3, 1, cv2.LINE_AA)
        cv2.putText(img, "coke / camera / flashlight are not trained: no box here", (8, 838), FONT, 0.45, (170,) * 3, 1, cv2.LINE_AA)
        if now - came > STALE:
            cv2.rectangle(img, (0, 0), (799, 40), (0, 0, 200), -1)
            cv2.putText(img, "NO NEW IMAGE  %.0f s" % (now - came), (10, 29), FONT, 0.9, (255,) * 3, 2, cv2.LINE_AA)
        return img

    def send(self, img):
        jpeg = to_jpeg(img, 80)
        self.live.put(jpeg)
        try:
            if self.link is None:
                self.link = socket.create_connection(("127.0.0.1", 9000), timeout=1)
                self.link.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 ** 17)      # ためて遅れないように、小さくする
                self.link.settimeout(5)
            self.link.sendall(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n%s\r\n" % (len(jpeg), jpeg))
            self.sent.n += 1
        except OSError:                          # ffmpeg が始まっていないか、落ちた。次の回でつなぎ直す
            if self.link is not None:
                self.link.close()
            self.link = None

    def stream(self):
        last = 0.0
        while True:
            begin, frame = time.time(), self.frame
            if frame is not None and (frame[0] != last or begin - frame[0] > STALE):
                last = frame[0]
                self.send(self.draw(frame))
            wait = 1 / FPS if frame is None or begin - frame[0] < STALE else 1.0      # 止まっている間は、1秒に1枚だけ出す
            time.sleep(max(0.01, begin + wait - time.time()))

    def photo(self, clock):
        """その時刻（シミュレーションの秒）にいちばん近い画像。認識の枠は重ねない"""
        msg = front_web.pick(self.recent.images, clock)
        return None if msg is None else to_jpeg(cv2.cvtColor(pixels(msg), cv2.COLOR_RGB2BGR), 92)

    def seen(self):
        now, frame, (looked, found) = time.time(), self.frame, self.found
        return {"age": None if frame is None else round(now - frame[0], 1), "found": [t for _, _, t in found] if now - looked < STALE else []}

    def status(self):
        now, frame, (seen, found) = time.time(), self.frame, self.found
        got, sent, looked = self.got.rate(), self.sent.rate(), self.looked.rate()
        if frame is None:
            state = "カメラの画像を待っています（%s）" % TOPIC
        elif now - frame[0] > STALE:
            state = "画像が %.0f 秒来ていません（止まっている間は最後の画像を出します）" % (now - frame[0])
        elif self.link is None:
            state = "RTSP サーバーにつながりません（つなぎ直しています）"
        else:
            state = "配信中"
        names = "、".join(text for _, _, text in found) if now - seen < STALE else ""
        return ["フロントカメラ  %s" % URL,
                "状態: %s" % state,
                "映像 %.1f 枚/秒（届いた画像 %.1f 枚/秒）  認識 %.1f 回/秒" % (sent, got, looked),
                "見えている物: %s" % (names or "なし"),
                "名前が出ない物: コーラ、カメラ、懐中電灯（学習していないので、飛行では2眼で探す）",
                "窓を開き直す（作業用の枠で）: %s" % REOPEN]


def show(lines):
    print("\033[H\033[2J" + "\n".join(lines), flush=True)


def main():
    cv2.setNumThreads(1)
    while not master_alive():
        show(["フロントカメラ  %s" % URL, "状態: シミュレータの ROS を待っています"])
        time.sleep(2)
    # /clock と /rosout は使わない（/clock は回数が多く、受けるだけで CPU を使う）
    rospy.init_node("front_rtsp", anonymous=True, disable_rosout=True, disable_rostime=True, disable_signals=True)
    front = Front()
    front_web.serve(WEB, front.live, front.photo, front.seen)
    rospy.Subscriber(TOPIC, Image, front.receive, queue_size=1, buff_size=2 ** 24)
    for work in (front.look, front.stream):
        threading.Thread(target=guard, args=(work,), daemon=True).start()
    missed = 0
    while missed < 3:                            # ROS が消えたら（シミュレータを止めたら）終わる
        show(front.status())
        time.sleep(2)
        missed = 0 if master_alive() else missed + 1
    print("シミュレータの ROS が止まったので、配信を終わります", flush=True)
    os._exit(0)


def guard(work):
    """どちらかの処理が落ちたら、止まったまま気づかないことがないように、全体を終わらせる"""
    try:
        work()
    except Exception:
        import traceback
        traceback.print_exc()
        sys.stderr.flush()
        os._exit(1)


main()
