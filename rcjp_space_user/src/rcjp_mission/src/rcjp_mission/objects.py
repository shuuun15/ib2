"""飛びながら見えた撮影対象の位置を覚える。ROS に依存しない。座標は iss_body。"""
import numpy as np

from rcjp_mission.detect import ASTRONAUT, CLASSES

RADIUS = {"laptop": 0.22, "tape": 0.10, "coke": 0.14, "ctb": 0.33, "astrobee": 0.20, "astronaut": 0.60}
FADE = 20.0                   # 古い観測ほど軽くする時間 [s]。可搬物は船内から見て毎秒 4〜5 mm 動く


class Thing:
    """見つけた物1つ"""

    def __init__(self, p, stamp):
        self.p, self.weight, self.count = p.copy(), 0.0, 0
        self.votes = np.zeros(len(CLASSES))                  # 種類ごとの、確からしさの合計
        self.number = 0.0                                    # 箱の番号が、指示とどれだけ合うか（合えば正）
        self.last = stamp

    @property
    def cls(self):
        return int(self.votes.argmax())


class Objects:
    def __init__(self):
        self.things = []

    def add(self, cls, conf, p, distance, stamp):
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
        w = conf / distance ** 2
        t.weight *= np.exp(-max(stamp - t.last, 0.0) / FADE)
        t.last = max(stamp, t.last)
        t.p = (t.p * t.weight + p * w) / (t.weight + w)
        t.weight += w
        t.count += 1
        t.votes[cls] += conf
        return t
