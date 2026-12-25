"""カメラの画像を受け取り、2眼の距離、宇宙飛行士、撮影対象を調べ続ける。"""
import collections
import os
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import Image

from rcjp_mission import box_number
from rcjp_mission.detect import ASTRONAUT, Yolo, astronaut_center, locate
from rcjp_mission.objects import Objects
from rcjp_mission.space_map import DATA, wall_distance
from rcjp_mission.stereo import RIGHT_CAMERA, View, depth

EVERY = 0.2                   # 調べる間隔 [s]
# 撮影対象がありうる範囲（iss_body）
LOW, HIGH = np.array([9.7, -12.0, 3.8]), np.array([12.3, -7.2, 6.15])


def pixels(msg):
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)[:, :, :3]


class Cameras:
    """3つのカメラの、いちばん新しい画像"""

    def __init__(self):
        self._frames = {k: collections.deque(maxlen=4) for k in ("main", "left", "right")}
        for name, frames in self._frames.items():
            rospy.Subscriber("/camera_{}/image_raw".format(name), Image, frames.append, queue_size=1, buff_size=2 ** 24)

    def main(self):
        """（時刻 [s], 画像）。まだ届いていなければ None"""
        frames = self._frames["main"]
        if not frames:
            return None
        m = frames[-1]
        return m.header.stamp.to_sec(), pixels(m)

    def stereo(self):
        """（時刻 [s], 右, 左）。左右の時刻がそろった、いちばん新しい組。なければ None"""
        left = list(self._frames["left"])
        for r in reversed(list(self._frames["right"])):
            for l in reversed(left):
                if abs((r.header.stamp - l.header.stamp).to_sec()) < 0.02:
                    return r.header.stamp.to_sec(), pixels(r), pixels(l)
        return None


class Vision:
    """2眼の画像を EVERY 秒おきに調べる。結果は view（いちばん新しい1回）と objects（たまった記録）で見る。

    body_at(stamp) は、その時刻の機体の姿勢（iss_body、4x4）を返す。わからなければ None
    """

    def __init__(self, cameras, body_at):
        self.cameras, self._body_at = cameras, body_at
        self.find = Yolo(os.path.join(DATA, "objects.onnx"))
        self._digits = Yolo(os.path.join(DATA, "digits.onnx"), conf=0.4)
        self.view, self.objects, self.number = None, Objects(), None
        self.seconds = collections.deque(maxlen=400)         # 1回にかかった実時間
        self._running = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def warm_up(self):
        """1回目は遅いので、競技を始める前に動かしておく"""
        blank = np.zeros((800, 800, 3), np.uint8)
        self.find(blank)
        self._digits(blank[:320, :320])
        depth(blank, blank)

    def start(self):
        self._running.set()

    def read(self, rgb, box):
        """箱の番号が、指示の番号にどれだけ合うか"""
        return box_number.score(box_number.join(self._digits(box_number.crop(rgb, box))), self.number) if self.number else 0.0

    def _run(self):
        last = 0.0
        while not rospy.is_shutdown():
            self._running.wait()
            pair = self.cameras.stereo()
            if pair is None or 0 <= pair[0] - last < EVERY:
                time.sleep(0.005)
                continue
            last = pair[0]
            t = time.time()
            try:
                self._look(*pair)
            except Exception:                                # 1枚の失敗で、見るのをやめない
                rospy.logerr("画像を調べられない", exc_info=True)
            self.seconds.append(time.time() - t)

    def _look(self, stamp, right, left):
        body = self._body_at(stamp)
        if body is None:
            return
        camera, z = body @ RIGHT_CAMERA, depth(right, left)
        people = []
        for d in self.find(right):
            if d.cls == ASTRONAUT:
                c = astronaut_center(d, z, camera, wall_distance)
                if c is not None:
                    people.append(c)
                continue
            p, distance = locate(d, z, camera)
            if np.all(p > LOW) and np.all(p < HIGH):
                t = self.objects.add(d.cls, d.conf, p, distance, stamp)
                if d.name == "ctb" and distance < 3.3 and not d.cut:
                    t.number += self.read(right, d.box)
        self.view = View.from_depth(stamp, body, z, people)
