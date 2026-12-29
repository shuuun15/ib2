"""カメラの画像を受け取って調べ続け、見えた撮影対象の位置を覚える。"""
import collections
import os
import threading
import time

import numpy as np
import rospy
from sensor_msgs.msg import Image

from rcjp_mission.camera import (
    ASTRONAUT,
    CLASSES,
    RIGHT_CAMERA,
    View,
    Yolo,
    astronaut_center,
    depth,
    join_digits,
    locate,
    number_crop,
    number_score,
)
from rcjp_mission.control import carried
from rcjp_mission.world import DATA, wall_distance

# ===== 撮影対象の位置を覚える =====

RADIUS = {"laptop": 0.22, "tape": 0.10, "coke": 0.14, "ctb": 0.33, "astrobee": 0.20, "astronaut": 0.60}
FADE = 20.0                   # 古い観測ほど軽くする時間 [s]
# コーラ缶だけは、宇宙空間に対しても天井（-z）へ流れ、触れると止まる。速さは飛行16回のうち14回で 17〜20 mm/s、2回は約 9.5 mm/s。
# 遅いときは天井側へ行きすぎて見積もるが、撮影位置が遠くなるより安全。REST は、止まったときの壁から中心まで [m]
RISING, RISE, REST = "coke", 0.017, 0.12


class Thing:
    """見つけた物1つ"""

    def __init__(self, p, stamp):
        self.p, self.weight, self.count = p.copy(), 0.0, 0
        self.votes = np.zeros(len(CLASSES))                  # 種類ごとの、確からしさの合計
        self.number = 0.0                                    # 箱の番号が、指示とどれだけ合うか（合えば正）
        self.last = stamp                                    # 最後に位置を測った時刻
        self.whole = False                                   # 全体が写ったことがあるか

    @property
    def cls(self):
        return int(self.votes.argmax())


class Objects:
    def __init__(self):
        self.things, self._station, self._stamp = [], None, None

    def carry(self, station, stamp=None):
        """覚えた物を、stamp までに船内で流れた分だけ動かす。見ていない物も流れるため。station は今の姿勢（Robot.station）"""
        rise = RISE * max(stamp - self._stamp, 0.0) if None not in (stamp, self._stamp) else 0.0
        for t in self.things:
            t.p = carried(t.p, self._station, station)
            if CLASSES[t.cls] == RISING:
                p = t.p - [0, 0, rise]
                t.p = p if wall_distance(p) > REST else t.p
        self._station, self._stamp = station, stamp

    def add(self, cls, conf, p, distance, stamp, cut=False):
        """見えた物を覚える。cut は、画面の端で切れているか。すぐそばの物は端だけが写り、枠の中心が物の中心から
        大きくずれるので、全体が写ったことのある物の位置には使わない"""
        def same(t):
            near = max(0.30, RADIUS[CLASSES[cls]]) + 0.08 * distance
            person = (cls == ASTRONAUT) != (t.cls == ASTRONAUT)
            return np.linalg.norm(t.p - p) < near and not person
        close = [t for t in self.things if same(t)]
        if close:
            t = min(close, key=lambda t: np.linalg.norm(t.p - p))
        else:
            t = Thing(p, stamp)
            self.things.append(t)
        t.count += 1
        t.votes[cls] += conf
        if cut and t.whole:
            return t
        if not cut and not t.whole:
            t.whole, t.weight = True, 0.0
        w = conf / distance ** 2
        t.weight *= np.exp(-max(stamp - t.last, 0.0) / FADE)
        t.last = max(stamp, t.last)
        t.p = (t.p * t.weight + p * w) / (t.weight + w)
        t.weight += w
        return t


# ===== 画像を受け取って調べる =====

EVERY = 0.2                   # 調べる間隔 [s]
# 撮影対象がありうる範囲（iss_body）。固定されていない物は天井のほうへ流れ、天井のくぼみ（z = 3.5 m）まで入る
LOW, HIGH = np.array([9.7, -12.0, 3.4]), np.array([12.3, -7.2, 6.15])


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
    station() は、宇宙空間でのきぼうの姿勢（Robot.station）を返す
    """

    def __init__(self, cameras, body_at, station):
        self.cameras, self._body_at, self._station = cameras, body_at, station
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
        return number_score(join_digits(self._digits(number_crop(rgb, box))), self.number) if self.number else 0.0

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
        self.objects.carry(self._station(), stamp)
        camera, z = body @ RIGHT_CAMERA, depth(right, left)
        found, people, parts = self.find(right), [], []
        cut = [d for d in found if d.cls == ASTRONAUT and d.cut]
        for d in found:
            if d.cls == ASTRONAUT:
                c = astronaut_center(d, z, camera, wall_distance)
                if c is not None:                            # 切れた枠の中に入っている枠も、その人の体の一部とみなす
                    (parts if d.cut or any(d.inside(o) for o in cut) else people).append(c)
                continue
            p, distance = locate(d, z, camera)
            if np.all(p > LOW) and np.all(p < HIGH):
                t = self.objects.add(d.cls, d.conf, p, distance, stamp, d.cut)
                if d.name == "ctb" and distance < 3.3 and not d.cut:
                    t.number += self.read(right, d.box)
        self.view = View.from_depth(stamp, body, z, people, parts)
