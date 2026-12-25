"""撮影する位置と、そこを回る道を決める。ROS に依存しない。座標は iss_body。

位置の候補は、点検エリアを 10 cm 刻みに分けた点のうち、壁から 25 cm 以上離れた所。
"""
import os

import numpy as np

from rcjp_mission.detect import CLASSES
from rcjp_mission.pilot import ACC, VMAX, WMAX, turn_acc
from rcjp_mission.space_map import DATA, RADIUS

# 固定対象の位置（公開されている設定の値）
FIXED = {
    "equipment": (10.0, -9.0, 4.3),
    "airlock": (10.925918579101562, -10.028264999389648, 5.313942909240723),
    "window": (11.7, -11.364152908325195, 4.573802947998047),
}
# 物の中心から端まで [m]。箱は向きがわからないので、最大の 0.43 m より少し小さい、平均的な値を使う
EXTENT = {"laptop": 0.27, "tape": 0.10, "coke": 0.16, "ctb": 0.38, "astrobee": 0.25, "astronaut": 0.90}

GAP = 0.05                    # 物との間に残す隙間 [m]
WALL_KEEP = 0.17              # 飛ぶ線を壁から離す距離 [m]（機体の中心から）
NEAR = 0.58                   # これより近い撮影位置は、なるべく避ける [m]
DETOUR = 12.0                 # まっすぐ飛べない線は、点を1つはさむ分だけ遅いとみなす [s]
_TURN = turn_acc(np.array([0, 0, 1.0]))


def distance(a, b):
    return np.linalg.norm(np.asarray(a) - b, axis=-1)


def ramp(d, v, a):
    """止まった所から d だけ動いて止まるまでの時間。v は速さの上限、a は加速の上限"""
    return np.where(d < v * v / a, 2 * np.sqrt(np.maximum(d, 0) / a), d / v + v / a)


def leg(p0, f0, p1, f1):
    """位置 p0・正面の向き f0 から p1・f1 へ動く時間。進みながら向きを変える"""
    turn = np.arccos(np.clip((np.asarray(f0) * f1).sum(-1), -1, 1))
    return np.maximum(ramp(distance(p1, p0), VMAX, ACC), ramp(turn, WMAX, _TURN))


def distance_to_line(a, b, c):
    """線分 a-b と点 c の距離"""
    u = b - a
    t = np.clip(((c - a) * u).sum(-1) / np.maximum((u * u).sum(-1), 1e-9), 0, 1)
    return np.linalg.norm(a + t[..., None] * u - c, axis=-1)


class Room:
    """船内の空き具合（壁までの距離、10 cm 刻み）と、撮影位置の候補"""

    def __init__(self):
        z = np.load(os.path.join(DATA, "clear.npz"))
        self._clear, self._low, self._size = z["c"], z["lo"], float(z["s"])
        i = np.argwhere(self._clear >= 0.25)
        q = self._low + (i + 0.5) * self._size
        k = ((q >= [10.15, -11.35, 4.15]) & (q <= [11.85, -8.15, 5.85])).all(1)
        self.points, self.gaps = q[k], self._clear[tuple(i[k].T)]

    def gap(self, q):
        """壁までの距離"""
        i = ((q - self._low) / self._size).astype(int)
        return self._clear[tuple(np.clip(i[..., a], 0, self._clear.shape[a] - 1) for a in range(3))]


class Paths:
    """まっすぐ飛べる線かどうか。things はよける物 [(中心, 種類の番号)]"""

    def __init__(self, room, things):
        self.room = room
        self.balls = [(np.asarray(p, float), EXTENT[CLASSES[c]] + RADIUS + GAP) for p, c in things]

    def lack(self, a, b, n=16):
        """a から b へ飛ぶと、物や壁にどれだけ近づきすぎるか [m]。0 なら通れる。

        始めか終わりがすでに近いときは、それ以上近づかなければよいとみなす。
        """
        a, b = np.asarray(a, float), np.asarray(b, float)
        out = 0.0
        for p, r in self.balls:
            limit = np.minimum(r, np.minimum(distance(a, p), distance(b, p)) - 0.02)
            out = out + np.maximum(0, limit - distance_to_line(a, b, p))
        t = np.linspace(0, 1, n).reshape((n,) + (1,) * np.broadcast(a, b).ndim)
        w = self.room.gap(a + t * (b - a))
        return out + np.maximum(0, np.minimum(WALL_KEEP, np.minimum(w[0], w[-1]) - 0.01) - w.min(0))

    def via(self, a, b):
        """まっすぐ飛べないときに、はさむ点のリスト。まっすぐ飛べるか、よい点がなければ空"""
        if self.lack(a, b, 60) <= 1e-6:
            return []
        q = self.room.points[self.room.gaps >= 0.28]
        for p, r in self.balls:
            q = q[distance(q, p) > r]
        if not len(q):
            return []
        time = ramp(distance(q, a), VMAX, ACC) + ramp(distance(q, b), VMAX, ACC)
        cost = time + 1e3 * (self.lack(a, q, 60) + self.lack(q, b, 60))
        i = cost.argmin()
        return [q[i]] if cost[i] < 100 else []

    def spots(self, target, reach):
        """target を撮れる位置の候補（位置、正面の向き、好ましくなさ [s]）。距離は reach 以内"""
        q = self.room.points
        free = np.ones(len(q), bool)
        for p, r in self.balls:
            free &= distance(q, p) > r
        d = np.asarray(target, float) - q
        r = np.linalg.norm(d, axis=1)
        tilt = abs(np.degrees(np.arcsin(np.clip(d[:, 2] / np.maximum(r, 1e-6), -1, 1))))
        for steep, far in ((35, reach), (45, reach), (50, 0.90)):
            k = np.flatnonzero(free & (r > 0.3) & (r <= far) & (tilt <= steep))
            if len(k):
                break
        r = r[k]
        dislike = 8 * np.maximum(0, NEAR - r) + 0.5 * np.maximum(0, r - 0.7) + 3 * np.maximum(0, 0.33 - self.room.gaps[k])
        return q[k], d[k] / r[:, None], dislike


class Stop:
    """次の撮影位置"""

    def __init__(self, p, via, seconds):
        self.p, self.via = p, via             # 位置と、そこへ行くまでにはさむ点
        self.seconds = seconds                # 全部撮って帰りの出発点に着くまでの見積もり [s]


def plan(room, here, face, targets, things, end):
    """全部撮って end に着くまでがいちばん早くなるように撮影位置を選び、最初の1つを返す。撮れる位置がなければ None

    targets: 撮る順の [(位置, 距離の上限)]（1つか2つ）、face: 今の正面の向き、end: (帰りの出発点, 正面の向き)
    """
    paths = Paths(room, things)

    def cost(a, fa, b, fb):
        lack = paths.lack(a, b)
        return leg(a, fa, b, fb) + np.where(lack > 1e-6, DETOUR + 20 * lack, 0.0)

    found = []
    for target, reach in targets:
        q, f, dislike = paths.spots(target, reach)
        if not len(q):
            break
        come, leave = cost(here, face, q, f) + dislike, cost(q, f, *end) + dislike
        k = np.argsort(np.minimum(come, leave))[:200]
        found.append([v[k] for v in (q, f, come, leave)])
    if not found:
        return None
    q, f, come, leave = found[0]
    if len(found) == 1:
        total = come + leave
        i = total.argmin()
    else:
        q2, f2, _, leave = found[1]
        total = come[:, None] + cost(q[:, None], f[:, None], q2[None], f2[None]) + leave[None]
        i = np.unravel_index(total.argmin(), total.shape)[0]
    return Stop(q[i], paths.via(np.asarray(here, float), q[i]), float(total.min()))


def return_point(room, things, y=-9.0, near=(10.936, -9.0, 4.90)):
    """帰りの出発点。y の面で、壁と物から離れていて、near にいちばん近い点"""
    q = np.stack(np.meshgrid(np.arange(10.3, 11.61, 0.1), [y], np.arange(4.3, 5.61, 0.1), indexing="ij"), -1).reshape(-1, 3)
    cost = 3 * np.maximum(0, 0.35 - room.gap(q)) + 0.3 * distance(q, near)
    for p, c in things:
        cost += 5 * np.maximum(0, EXTENT[CLASSES[c]] + 0.20 - distance(q, p))
    return q[cost.argmin()]
