"""撮影する位置と、そこを回る道を決める。ROS に依存しない。座標は iss_body。

位置の候補は、点検エリアを 10 cm 刻みに分けた点のうち、壁から 25 cm 以上離れた所。
"""
import os

import numpy as np

from rcjp_mission.camera import CLASSES
from rcjp_mission.control import ACC, course, PASSING, toward, turn_acc, VMAX, WMAX
from rcjp_mission.world import DATA, RADIUS, wall_distance

# 固定対象の位置（公開されている設定の値）
FIXED = {
    "equipment": (10.0, -9.0, 4.3),
    "airlock": (10.925918579101562, -10.028264999389648, 5.313942909240723),
    "window": (11.7, -11.364152908325195, 4.573802947998047),
}
# 物の中心から、いちばん遠い端まで [m]
EXTENT = {"laptop": 0.32, "tape": 0.10, "ctb": 0.43, "astrobee": 0.25, "astronaut": 0.90, "unknown": 0.20}

GAP = 0.10                    # 物との間に残す隙間 [m]。覚えた位置の誤差（ふつう 0.1 m、ノートPCで 0.2 m まで）を見込む
ROOMY = 0.10                  # 帰り始めは、GAP のほかにこれだけ離れた道を選ぶ [m]。飛んでいる約7秒のあいだに、物との間が 6 cm ほど縮む
ASIDE = 0.45                  # 撮りに行くときは、小さい物でも中心からこれだけ離す [m]。すぐ横を通ると、カメラを向けるのが追いつかない
WALL_KEEP = 0.20              # 飛ぶ線を壁から離す距離 [m]（機体の中心から）
NEAR = 0.58                   # これより近い撮影位置は、なるべく避ける [m]
WAYS = 200                    # はさむ点の候補のうち、実際に通る道まで調べる数
DETOUR = 12.0                 # まっすぐ飛べない線は、点を1つはさむ分だけ遅いとみなす [s]
_TURN = turn_acc(np.array([0, 0, 1.0]))


def fixed_target(name):
    """指示に書かれた固定対象の名前から、位置を返す。知らない名前なら None"""
    return next((p for k, p in FIXED.items() if k in name.lower()), None)


def distance(a, b):
    return np.linalg.norm(np.asarray(a) - b, axis=-1)


def ramp(d, v, a, u=0.0):
    """d だけ先で止まるまでの時間。v は速さの上限、a は加速の上限、u は今の速さ。止まりきれないときは、行きすぎてから戻る"""
    past = np.maximum(u * u / (2 * a) - d, 0)
    top = np.sqrt(np.maximum(a * d + u * u / 2, 0))                # 上限がないときの、いちばん速い速さ
    ahead = np.where(top < v, 2 * top - u, v - u + (d + u * u / (2 * a)) * a / v) / a
    return np.where(past > 0, u / a + 2 * np.sqrt(past / a), ahead)


def leg(p0, f0, p1, f1, v0=np.zeros(3)):
    """位置 p0・正面の向き f0・速度 v0 から、p1・f1 へ動いて止まるまでの時間。進みながら向きを変える"""
    turn = np.arccos(np.clip((np.asarray(f0) * f1).sum(-1), -1, 1))
    way = np.asarray(p1) - p0
    d = np.linalg.norm(way, axis=-1)
    u = np.maximum((way * v0).sum(-1) / np.maximum(d, 1e-9), 0)
    astray = np.sqrt(np.maximum(np.dot(v0, v0) - u * u, 0))        # 横へそれる速さと、離れる速さ
    return np.maximum(ramp(d, VMAX, ACC, u) + astray / ACC, ramp(turn, WMAX, _TURN))


def distance_to_line(a, b, c):
    """線分 a-b と点 c の距離"""
    u = b - a
    t = np.clip(((c - a) * u).sum(-1) / np.maximum((u * u).sum(-1), 1e-9), 0, 1)
    return np.linalg.norm(a + t[..., None] * u - c, axis=-1)


def around(p, v, q, goal):
    """位置 p、速度 v から、点 q を止まらずに抜けて goal へ飛ぶと通る位置（0.3 秒ごと）と、goal の手前 PASSING に着くまでの時間。

    q の手前 PASSING で次へ向かうので、角の内側を通る。q をいくつか並べて（n x 3）渡し、位置は（時刻 x n x 3）で返す
    """
    p, v = np.broadcast_to(p, q.shape), np.broadcast_to(v, q.shape)
    turned, seconds, path = np.zeros(len(q), bool), np.full(len(q), np.inf), [p]
    for k in range(1, 601):
        dv = toward(np.where(turned[:, None], goal, q))(p, v) - v
        v = v + dv * np.minimum(1.0, ACC * 0.1 / np.maximum(np.linalg.norm(dv, axis=-1, keepdims=True), 1e-9))
        p = p + v * 0.1
        turned |= distance(p, q) < PASSING
        seconds[turned & np.isinf(seconds) & (distance(p, goal) < PASSING)] = 0.1 * k
        if k % 3 == 0:
            path.append(p)
        if np.isfinite(seconds).all():
            break
    return np.array(path), seconds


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
    """まっすぐ飛べる線かどうか。things はよける物 [(中心, 種類の番号)]、aside は小さい物でも中心から離す距離 [m]"""

    def __init__(self, room, things, aside=0.0):
        self.room = room
        self.balls = [(np.asarray(p, float), max(EXTENT[CLASSES[c]] + RADIUS + GAP, aside)) for p, c in things]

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

    def clear(self, path):
        """path（通る位置。道をいくつか並べて（時刻 x n x 3）渡してもよい）のどこでも、よける物と壁から離れているか。

        始めか終わりがすでに近いときは、それ以上近づかなければよい
        """
        def far(d, keep):
            return d.min(0) >= np.minimum(keep, np.minimum(d[0], d[-1]) - 0.02)
        return np.all([far(self.room.gap(path), WALL_KEEP)] + [far(distance(path, p), r) for p, r in self.balls], 0)

    def via(self, a, b, v=np.zeros(3)):
        """まっすぐ飛べないときに、はさむ点のリスト。まっすぐ飛べるか、よい点がなければ空。v は a での速度

        a、点、b を結ぶ線で候補を絞り、残りは、今の速度から点の手前で曲がって実際に通る道で比べる
        """
        if self.lack(a, b, 60) <= 1e-6:
            return []
        q = self.room.points[self.room.gaps >= 0.28]
        for p, r in self.balls:
            q = q[distance(q, p) > r]
        if not len(q):
            return []
        time = ramp(distance(q, a), VMAX, ACC) + ramp(distance(q, b), VMAX, ACC)
        cost = time + 1e3 * (self.lack(a, q, 60) + self.lack(q, b, 60))
        if cost.min() >= 100:
            return []
        q = q[cost.argsort()[:WAYS]]
        path, seconds = around(a, v, q, b)
        return [q[(seconds + 1e3 * self.lack_along(path, b)).argmin()]]

    def lack_along(self, path, end):
        """end（1つか、道ごとの n x 3）へ向かう道 path（時刻 x n x 3）が、物や壁にどれだけ近づきすぎるか [m]。壁は細かい点で測る。

        始めか end がすでに近いときは、それ以上近づかなければよいとみなす
        """
        def least(keep, there, slack):
            return np.minimum(keep, np.minimum(*there) - slack)
        walls = wall_distance(path[0, 0]), wall_distance(end)
        out = np.maximum(0, least(WALL_KEEP, walls, 0.01) - wall_distance(path).min(0))
        for p, r in self.balls:
            out = out + np.maximum(0, least(r, (distance(path[0, 0], p), distance(end, p)), 0.02) - distance(path, p).min(0))
        return out

    def way_out(self, p, v, line, y):
        """位置 p、速度 v から、奥行き y の面のどこかへまっすぐ向かい、手前の line を早く越える点。よい点がなければ None

        物との間に ROOMY の余裕がない道は、足りない分に応じて、最大 1 秒遅いとみなす
        """
        q = np.stack(np.meshgrid(np.arange(10.3, 11.61, 0.1), [y], np.arange(4.3, 5.61, 0.1), indexing="ij"), -1).reshape(-1, 3)
        path = np.concatenate([np.broadcast_to(p, (1,) + q.shape), course(p, v, q)])
        seconds = 0.5 * (path[..., 1] > line).argmax(0) + 0.3 * distance(q, [10.936, y, 4.90])
        ok, tight = self.lack_along(path, q) <= 1e-6, np.zeros(len(q))
        for c, r in self.balls:               # 始めから近い物は、それ以上近づかなければよい。向かう点が近い道は、許さない
            near, start = distance(path, c).min(0), distance(p, c)
            ok &= near >= min(r, start - 0.02)
            tight = np.maximum(tight, np.minimum(r + ROOMY, start) - near)
        seconds = seconds + np.minimum(1.0, tight / ROOMY)
        return q[np.where(ok, seconds, np.inf).argmin()] if ok.any() else None

    def spots(self, target, reach):
        """target を撮れる位置の候補（位置、正面の向き、好ましくなさ [s]）。距離は reach 以内。

        天井に着いた物は、見上げる角度を急にして、近さを保つ。すぐ前を物にふさがれて候補がないときは、物との隙間を詰める。
        それでもなければ、いちばん近くまで行ける所を返す。
        """
        q = self.room.points
        gap = np.full(len(q), np.inf)
        for p, r in self.balls:
            gap = np.minimum(gap, distance(q, p) - r)
        d = np.asarray(target, float) - q
        r = np.linalg.norm(d, axis=1)
        tilt = abs(np.degrees(np.arcsin(np.clip(d[:, 2] / np.maximum(r, 1e-6), -1, 1))))
        for gap_lost, steep, far in ((0, 35, reach), (0, 45, reach), (0, 65, reach), (0, 50, 0.90), (GAP / 2, 50, 0.90),
                                     (GAP, 50, 0.90)):
            k = np.flatnonzero((gap > -gap_lost) & (r > 0.3) & (r <= far) & (tilt <= steep))
            if len(k):
                break
        else:
            k = np.where(gap > 0, r, np.inf).argmin()[None]
        r = r[k]
        dislike = 8 * np.maximum(0, NEAR - r) + 0.5 * np.maximum(0, r - 0.7) + 3 * np.maximum(0, 0.33 - self.room.gaps[k])
        return q[k], d[k] / r[:, None], dislike


class Sweep:
    """撮る物が見つからないときに、正面カメラを部屋のすみずみへ向けて回る順番"""

    REACH, WIDTH = 0.95, np.cos(np.radians(27))              # 1回の報告で確かめられる範囲（採点は 1.0 m、30 度）

    def __init__(self, room):
        q = room.points
        self._q = q[(np.round((q - q.min(0)) / 0.1).astype(int) % 4 == 2).all(1) & (room.gaps >= 0.28)]
        a, b = np.radians(np.meshgrid(np.arange(0, 360, 45), (-50, 0, 50)))
        self._f = np.stack([np.cos(b) * np.cos(a), np.cos(b) * np.sin(a), np.sin(b)], -1).reshape(-1, 3)
        axes = [np.arange(lo, hi, 0.2) for lo, hi in ((10.0, 12.01), (-11.4, -8.0), (3.7, 5.91))]
        cells = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
        cells = cells[wall_distance(cells) > 0.1]
        d = cells[None] - self._q[:, None]
        r = np.linalg.norm(d, axis=-1)
        ahead = np.einsum("pcx,fx->pfc", d, self._f)
        self._sees = (r[:, None] < self.REACH) & (ahead > self.WIDTH * r[:, None])
        self._left = np.ones(len(cells), bool)

    def next(self, here, face, paths):
        """今の位置と向きから次に行く（位置, 正面の向き）。もう行く所がなければ (None, None)"""
        new = (self._sees & self._left).sum(-1)
        blocked = np.any([distance(self._q, p) < r for p, r in paths.balls] + [np.zeros(len(self._q), bool)], 0)
        time = 1.0 + leg(here, face, self._q[:, None], self._f[None]) + np.where(paths.lack(here, self._q) > 1e-6, 4.0, 0.0)[:, None]
        value = np.where(blocked[:, None] | (new < 8), 0.0, new / time)
        i, j = np.unravel_index(value.argmax(), value.shape)
        if value[i, j] == 0:
            return None, None
        self._left &= ~self._sees[i, j]
        return self._q[i], self._f[j]


class Stop:
    """次の撮影位置"""

    def __init__(self, p, via, seconds):
        self.p, self.via = p, via             # 位置と、そこへ行くまでにはさむ点
        self.seconds = seconds                # 全部撮って帰りの出発点に着くまでの見積もり [s]


def plan(room, here, face, targets, things, end, v=np.zeros(3), straight=None):
    """全部撮って end に着くまでがいちばん早くなるように撮影位置を選び、最初の1つを返す

    targets: 撮る順の [(位置, 距離の上限)]（1つか2つ）、face と v: 今の正面の向きと速度、end: (帰りの出発点, 正面の向き)
    straight: 今の動きのまま向かってよい位置かを調べる関数。渡すと、最初の位置をその中から選ぶ。なければ None を返す
    """
    paths = Paths(room, things, ASIDE)

    def cost(a, fa, b, fb, v0=np.zeros(3)):
        lack = paths.lack(a, b)
        return leg(a, fa, b, fb, v0) + np.where(lack > 1e-6, DETOUR + 20 * lack, 0.0)

    found = []
    for target, reach in targets:
        q, f, dislike = paths.spots(target, reach)
        if straight and not found:
            k = straight(q)
            if not k.any():
                return None
            q, f, dislike = q[k], f[k], dislike[k]
            come = leg(here, face, q, f, v) + dislike
        else:
            come = cost(here, face, q, f, v) + dislike
        leave = cost(q, f, *end) + dislike
        k = np.argsort(np.minimum(come, leave))[:200]
        found.append([v[k] for v in (q, f, come, leave)])
    q, f, come, leave = found[0]
    if len(found) == 1:
        total = come + leave
        i = total.argmin()
    else:
        q2, f2, _, leave = found[1]
        total = come[:, None] + cost(q[:, None], f[:, None], q2[None], f2[None]) + leave[None]
        i = np.unravel_index(total.argmin(), total.shape)[0]
    return Stop(q[i], [] if straight else paths.via(np.asarray(here, float), q[i], v), float(total.min()))


def return_point(room, things, y=-9.0, near=(10.936, -9.0, 4.90)):
    """帰りの出発点。y の面で、壁と物から離れていて、near にいちばん近い点"""
    q = np.stack(np.meshgrid(np.arange(10.3, 11.61, 0.1), [y], np.arange(4.3, 5.61, 0.1), indexing="ij"), -1).reshape(-1, 3)
    cost = 3 * np.maximum(0, 0.35 - room.gap(q)) + 0.3 * distance(q, near)
    for p, c in things:
        cost += 5 * np.maximum(0, EXTENT[CLASSES[c]] + 0.20 - distance(q, p))
    return q[cost.argmin()]
