"""経路の選び方と、よけながら片道を飛ぶ手順。ROS に依存しない。座標は iss_body。"""
import numpy as np

from rcjp_mission.control import ACC, VMAX, course, spend, toward
from rcjp_mission.world import CELL, CELLS, FRESH, INSIDE, LAYER, LOW, NX, SHAPE, STRIDE, SpaceMap, Y, cell

# ===== 残り時間、動きとカメラの向き =====
# 進む向き s は、行きが -1（y が減る）、帰りが +1。

THING, WALL, CENTER = 0.09, 0.06, 0.08        # 物・壁・宇宙飛行士の中心（0.52 m の外）との隙間の下限 [m]
WISH = 0.36                                   # 物との間に、できれば空けたい隙間 [m]
HEAVY = 2.5                                   # 隙間が狭い所を避ける強さ
GROW = 0.015                                  # 人との隙間の下限を、先の時刻ほど広げる量 [m/s]。人は動くため
SPARE = 0.06                                  # 次の行き先へまっすぐ向かう道で、物・人との隙間の下限に足す量 [m]

CYCLE = 0.7                                   # 引き直しの間隔 [s]
PATIENCE = 2.1                                # よける側が「まだ見ていない所」に戻ったとき、反対側へ移らずに見直す時間 [s]
DRIFT = 0.02                                  # 前の通路へこれより速く寄っているときだけ見直す。遅ければ、反対側へ移っても損がない [m/s]
STEPS, DT = 24, 0.5                           # 動きの候補を先まで計算する回数と刻み [s]
LANES = np.array([(x, z) for x in np.linspace(10.17, 11.71, 10) for z in np.linspace(4.13, 5.73, 10)])      # 通路（x, z）
SPEEDS = np.array([0.2, 0.14, 0.08, 0.0, -0.08])                                                        # 前へ進む速さ
AROUND = [(i, j, i * i + j * j) for i in (-1, 0, 1) for j in (-1, 0, 1)]
NEIGHBORS = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if i or j or k])
NEIGHBOR_DISTANCE = np.linalg.norm(NEIGHBORS, axis=1)


class Level:
    """進めない時間に応じた、条件のゆるめ方"""

    def __init__(self, until, margin, trust, through_unseen):
        self.until = until                    # 進めない時間がここまでなら、この条件を使う [s]
        self.margin = margin                  # 物との余裕の倍率
        self.trust = trust                    # 「見えた」を信じる時間の倍率
        self.through_unseen = through_unseen  # まだ見ていない所も通ってよいか


LEVELS = (Level(25, 1.0, 1.0, False), Level(60, 0.7, 1.5, False), Level(120, 0.45, 3.0, False), Level(1e9, 0.2, 1e9, True))


def thing_margin(space, level):
    """物との隙間の下限。測った誤差（2眼、位置のずれ）が大きいときは広げる。"""
    drift = np.hypot(space.offset[0], space.offset[2])
    return level.margin * (THING + np.clip(0.12 * (space.noise - 0.25), 0, 0.04) + min(0.7 * drift, 0.04))


def toll(thing, wall, center, k=1.0):
    """隙間が狭い所を通るときの割り増し"""
    return k * HEAVY * (6.0 * np.clip((WISH - thing) / WISH, 0, 1.3) ** 2
                        + 25.0 * np.clip((0.16 - thing) / 0.16, 0, 1.3) ** 2
                        + 15.0 * np.clip((0.14 - center) / 0.14, 0, 1.5) ** 2
                        + 4.0 * np.clip((0.25 - center) / 0.25, 0, 1.5) ** 2
                        + 3.0 * np.clip((0.13 - wall) / 0.13, 0, 1.5) ** 2)


def time_to_go(space, s, goal, margin, level, stuck, push=False):
    """升目ごとの、目標（y = goal）までの残り時間 [s]。目標の側から1層ずつ、となりの升目の値＋移動時間の最小を取る。

    地図の先（3.4 m より向こう）は、まっすぐ飛べるとみなす。進めないとき（stuck > 3）は、戻る動きも考える。
    """
    out = np.repeat(np.maximum((goal - Y) * s, 0) / VMAX, LAYER)
    w = slice(space.first * LAYER, space.last * LAYER)
    thing, wall, center, unseen = space.gaps(CELLS[w])
    cost = 1 + 0.5 * toll(thing, wall, center, 0.15 if push else 1.0)
    cost += (8.0 if stuck > 3 and not level.through_unseen else 1.0) * unseen
    if not push:
        cost += 25.0 * ((thing < margin) | (wall < WALL) | (center < CENTER))
    cost *= CELL / VMAX
    cost[~INSIDE[w]] = 1e4
    cost = cost.reshape(-1, NX, NX)
    by = {d: cost * np.sqrt(d) for d in (1, 2, 3)}

    n = space.last - space.first
    x = np.full((n, NX + 2, NX + 2), 1e6)
    order = np.arange(n)[::-s]
    end = order[0]
    x[end, 1:-1, 1:-1] = np.where(INSIDE[w].reshape(-1, NX, NX)[end], out[(space.first + end) * LAYER], 1e6)
    arrived = (Y[space.first:space.last] - goal) * s > -CELL / 2
    x[arrived] = 0.0
    for sweep in (order, order[::-1], order) if stuck > 3 else (order,):
        for a, k in enumerate(sweep):
            if a == 0 or arrived[k]:
                continue
            here, before = x[k, 1:-1, 1:-1], x[sweep[a - 1]]
            for i, j, d in AROUND:
                np.minimum(here, before[1 + i:NX + 1 + i, 1 + j:NX + 1 + j] + by[d + 1][k], out=here)
            for i, j, d in AROUND + AROUND[::-1]:
                if d:
                    np.minimum(here, x[k, 1 + i:NX + 1 + i, 1 + j:NX + 1 + j] + by[d][k], out=here)
    out[w] = x[:, 1:-1, 1:-1].ravel()
    return out


def descend(field, p, n=36):
    """残り時間がいちばん早く減る向きに、升目をたどった経路（約 2.5 m 先まで）"""
    c = np.clip(((p - LOW) / CELL).astype(int), 1, SHAPE - 2)
    out = []
    for _ in range(n):
        q = np.clip(c + NEIGHBORS, 0, SHAPE - 1)
        d = (field[c @ STRIDE] - field[q @ STRIDE]) / NEIGHBOR_DISTANCE
        i = d.argmax()
        if d[i] <= 1e-6:
            break
        c = np.clip(q[i], 1, SHAPE - 2)
        out.append(LOW + (c + 0.5) * CELL)
    return np.array(out).reshape(-1, 3)


def steer(p, v, lane, speed, s, goal, dt):
    """通路 lane へ寄りながら速さ speed で進むときの、速度の指令と、加速の限界を守った dt 秒後の速度。

    目標の線で止まるための減速は、横へ寄る動きより先に取る。ただし、横の動きを止めている途中なら、その分の加速は残す。
    """
    e = np.stack([lane[..., 0] - p[..., 0], lane[..., 1] - p[..., 2]], -1)
    d = np.linalg.norm(e, axis=-1)
    across = np.minimum(np.sqrt(2 * 0.64 * ACC * d), 0.16) * np.clip(d / 0.03, 0, 1)
    stop = np.sqrt(2 * 0.73 * ACC * np.maximum((goal - p[..., 1]) * s, 0))      # 目標の線で止まれる速さ
    along = np.minimum(np.minimum(speed, stop), np.sqrt(VMAX ** 2 - across ** 2))
    k = across / np.maximum(d, 1e-6)
    cmd = np.stack([e[..., 0] * k, s * along, e[..., 1] * k], -1)
    dv, most = cmd - v, ACC * dt
    step = dv * np.minimum(1.0, most / np.maximum(np.linalg.norm(dv, axis=-1), 1e-9))[..., None]

    side = dv * [1, 0, 1]                                                       # 横の動きを止めている途中なら、その分の加速を残す
    keep = np.minimum(np.linalg.norm(side, axis=-1), 0.64 * most) * ((side * v).sum(-1) < 0)
    brake = np.clip(v[..., 1] * s - stop, 0, np.sqrt(most ** 2 - keep ** 2))    # 目標の線で止まるのに要る減速
    late = ((brake > 0) & (step[..., 1] * s > -brake))[..., None]
    step = np.where(late, spend(most, brake[..., None] * [0, -s, 0], side), step)
    return np.where(late, v + 2 * step, cmd), v + step                          # 2倍は、次の指令まで同じ加速を続けるため


class AllSeen:
    """地図 space を、まだ見ていない所がないものとして見せる"""

    def __init__(self, space):
        self._space = space

    def __getattr__(self, name):
        return getattr(self._space, name)

    def gaps(self, q):
        thing, wall, center, unseen = self._space.gaps(q)
        return thing, wall, center, np.zeros_like(unseen)


def leaves(lane, last, p):
    """前の通路 last へ寄る途中なのに、通路 lane（いくつか並べてもよい）へ寄ると、向きが 60 度より大きく変わるか"""
    old, new = last - p[[0, 2]], lane - p[[0, 2]]
    far, n = np.linalg.norm(old), np.linalg.norm(new, axis=-1)
    return (far > 0.1) & (n > 0.05) & (new @ old < 0.5 * far * n)


class Choice:
    def __init__(self, lane, speed, safe, path):
        self.lane, self.speed = lane, speed   # 通路（x, z）と前へ進む速さ
        self.safe = safe                      # 見えている空間の中で、ぶつからずに止まれる動きか
        self.path = path                      # その動きで通る位置（DT ごと）


def choose(space, field, p, v, s, goal, margin, level, last, way, push=False, onward=False):
    """通路と速さの候補（約 540 通り）を 12 秒先まで計算し、早く着けて余裕のある動きを選ぶ。

    次の引き直しのあとで止まろうとしても、見えている空間の中でぶつからずに止まれる動きだけを選ぶ。
    そういう動きがなければ、余裕の足りない分がいちばん小さい動きにする。
    push は時間が尽きそうなときの最後の手段で、いちばん余裕のある道を条件なしで進む。
    onward なら、前の通路へ寄る向きを大きく変えないものだけから選ぶ。
    """
    ahead = way[[min(k, len(way) - 1) for k in (5, 9, 14, 20, 28)]][:, [0, 2]] if len(way) else LANES[:5]
    lanes = np.concatenate([LANES, ahead, [[p[0], p[2]]], [last.lane] if last else LANES[:1]])
    lane, speed = np.repeat(lanes, len(SPEEDS), 0), np.tile(SPEEDS, len(lanes))
    q, u = np.tile(p, (len(lane), 1)), np.tile(v, (len(lane), 1))
    path, vel = [], []
    for _ in range(STEPS):
        _, u = steer(q, u, lane, speed, s, goal, DT)
        q = q + u * DT
        path.append(q)
        vel.append(u)
    path, vel = np.array(path), np.array(vel)

    # すでに下限より近いときは、今より近づかなければよい
    thing0, wall0, center0, _ = space.gaps(p)
    low_thing, low_wall = min(margin, max(thing0 - 0.01, 0.04)), min(WALL, max(wall0 - 0.01, 0.03))
    low_center = min(CENTER, max(center0 - 0.02, 0.02))
    thing, wall, center, unseen = space.gaps(path)
    bad = (thing < low_thing) | (wall < low_wall) | (center < low_center)
    cost = (toll(thing, wall, center, 0.15 if push else 1.0) * DT * 0.5).sum(0) + (unseen * 0.5 * DT).sum(0)
    if not push:                              # 12 秒以内にぶつかりそうな動きは、後まわしにする
        cost += np.where(bad.any(0), 30.0 - np.where(bad.any(0), bad.argmax(0), 0) * 0.6, 0.0)
    end, last_v = path[-1], vel[-1]
    forward = last_v[:, 1] * s
    waste = (VMAX - np.clip(forward, -VMAX, VMAX)) ** 2 + (last_v ** 2).sum(-1) - forward ** 2
    cost += field[cell(end)] + waste / (2 * ACC * VMAX) * np.where((goal - end[:, 1]) * s > 0.5, 1.0, 0.0)
    cost += DT * (((goal - path[..., 1]) * s > 0.05) | (np.linalg.norm(vel, axis=-1) > 0.03)).sum(0)      # 着いて止まるまでの時間

    k = int(np.ceil(CYCLE / DT))
    b, bv = path[k - 1], vel[k - 1]
    n = np.linalg.norm(bv, axis=-1)
    part = np.linspace(0, 1, 9)[:, None]
    brake = b + bv / np.maximum(n, 1e-9)[:, None] * (n ** 2 / (2 * ACC))[:, None] * part[..., None] * 1.05
    after = CYCLE + part * n / ACC
    thing, wall, center, unseen = space.gaps(brake)
    thing = thing - GROW * after * space.is_body[cell(brake)]
    center = center - GROW * after
    safe = ((thing >= low_thing) & (wall >= low_wall) & (center >= low_center) & (~unseen | level.through_unseen)).all(0)
    safe &= ~bad[:k].any(0)
    lack = np.maximum(margin - thing, 0) + np.maximum(CENTER - center, 0) + 2 * np.maximum(WALL - wall, 0)
    lack = lack[-1] + lack.mean(0) + 0.15 * unseen.mean(0) + 0.1 * n

    if last is not None:
        cost[-len(SPEEDS):] -= 0.4            # 同じ通路を続けると少し得
    if s < 0 and p[1] < -7.9:                 # 点検エリアに入ったら、外へは戻らない（撮影の点が入らなくなるため）
        back = speed < 0
        cost[back] += 1e6
        safe &= ~back
        lack = lack + 9.0 * back
    if onward:
        safe &= ~leaves(lane, last.lane, p)
    if push:
        i = cost.argmin()
    elif safe.any():
        i = np.where(safe, cost, 1e9).argmin()
    else:
        i = (lack + 1e-4 * cost).argmin()
    return Choice(lane[i], speed[i], bool(safe.any()), path[:, i])


def is_clear(space, path, margin):
    """path（今から DT ごとの位置）が、見えている空間の中だけを通り、物・壁・人から離れているか。道をいくつか並べて（時刻 x n x 3）渡してもよい。

    地図より奥（y < LOW）は調べない
    """
    layer = (path[..., 1] - LOW[1]) // CELL
    thing, wall, center, unseen = space.gaps(path)
    grow = (GROW * DT * np.arange(1, len(path) + 1)).reshape((-1,) + (1,) * (path.ndim - 2))
    free = ((thing - grow * space.is_body[cell(path)] >= margin + SPARE) & (center - grow >= CENTER + SPARE)
            & (wall >= WALL + 0.02) & ~unseen & (layer >= space.first) & (layer < space.last))    # 用意した範囲の外は、わからない
    return (free | (layer < 0)).all(0)


def look_at(space, way, path, p, s, stuck):
    """カメラの向き。これから通る所の、まだ見ていない場所 → 経路の先の、まだ見ていない場所 → 経路の 1.2 m 先と前の間、の順に選ぶ。"""
    front = np.array([0, s, 0.0])

    def unit(x):
        return x / max(np.linalg.norm(x), 1e-6)

    def far(d):
        return way[min(np.searchsorted(np.linalg.norm(way - p, axis=1), d), len(way) - 1)] - p if len(way) else front

    def unseen(q):
        u = space.unseen_cell[cell(q)][space.gaps(q)[3]]
        d = np.linalg.norm(u - p, axis=1)
        return u[(d > 0.2) & (d < 1.6)][:1]

    q = unseen(path[:16])                     # これから 8 秒で通る所
    if len(q):
        return unit(q[0] - p)
    if stuck > 6 and int(stuck / 2.8) % 2:    # 進めないときは、まわりも見る
        side = np.array([[1.2, 0, 0], [0, 0, 1.2], [-1.2, 0, 0], [0, 0, -1.2]][int(stuck / 5.6) % 4])
        return unit(unit(far(1.2)) + side)
    q = unseen(way) if len(way) else way
    g = unit(q[0] - p if len(q) else far(1.2))
    return g if stuck > 3 else unit(front + g)


# ===== よけながら片道を飛ぶ =====
# robot に頼むのは次の4つだけで、試験場のロボットと本物のロボットで使い方をそろえる。
#   look(f)              2眼カメラを向き f へ向け、いちばん新しい View を返す。届いていなければ None
#   follow(policy, sec)  sec 秒のあいだ、policy(位置, 速度) が返す速度で飛ぶ
#   p, v, now            位置、速度、競技を始めてからの時刻
#   station              宇宙空間でのきぼうの姿勢（4x4）。漂っている物が船内を流れる分を求める

GIVE_UP = {-1: 700.0, 1: 820.0}               # 飛ぶのをやめる時刻 [s]
PUSH = {-1: 400.0, 1: 650.0}                  # 条件なしで進み始める時刻 [s]。着けない損のほうが、触れる減点より大きい


class Crossing:
    """片道。s は進む向き（行き -1、帰り +1）、goal は着く線の y。線で止まると遅いので、次の2つのときは止まらない。

    beyond（線の先の行き先）まで、見えている空間の中をまっすぐ行けるとわかったら、見続けながらそこへ向かう。
    leave(space) が True になったら、線に着く前でも、動いたまま終える。
    """

    def __init__(self, robot, s, goal, space=None, beyond=None, leave=lambda space: False, report=lambda **k: None):
        self._robot, self._s, self._goal, self._report = robot, s, goal, report
        self._beyond, self._leave, self._straight = beyond, leave, False
        self.space = space or SpaceMap(robot.p, robot.now)
        self._front = np.array([0, s, 0.0])
        self._last = self._field = None
        self._cycles = 0
        self._waited = -np.inf                # よける側を見直し始めた時刻
        self._best = (goal - robot.p[1]) * s
        self._slow = robot.now

    def _stuck(self):
        """進めていない時間 [s]。50 cm 進むと 60 秒ぶん戻る"""
        left = (self._goal - self._robot.p[1]) * self._s
        self._slow = min(self._robot.now, self._slow + 120.0 * max(self._best - left, 0.0))
        self._best = min(self._best, left)
        return self._robot.now - self._slow

    def cycle(self):
        """1回ぶん（見る → 地図 → 残り時間 → 動き → カメラの向き）を計算し、動き（位置と速度から速度の指令を返す関数）を返す。

        画像が届いていなければ None
        """
        robot, s, goal, space = self._robot, self._s, self._goal, self.space
        stuck = self._stuck()
        push = robot.now > PUSH[s]
        level = next(x for x in LEVELS if stuck < x.until)
        space.trust, space.keep = level.trust, level.margin
        view = robot.look(self._front)
        if view is None:
            return None
        p, v = robot.p, robot.v
        space.add(view, robot.now, p, robot.station)
        space.prepare(p, s)
        margin = thing_margin(space, level)
        if self._field is None or self._cycles % 3 == 0:
            self._field = time_to_go(space, s, goal, margin, level, stuck, push)
        way = descend(self._field, p)
        move = choose(space, self._field, p, v, s, goal, margin, level, self._last, way, push)
        path, wait = move.path, None if push else self._wait(move, p, v, margin, level, stuck, way)
        if wait:
            move, path = wait
        else:
            self._last = move
        self._straight = False
        if self._beyond is not None:
            onward = course(p, v, self._beyond)
            self._straight = bool(is_clear(space, onward, margin))
            if self._straight:
                way = path = onward
        self._front = look_at(space, way, path, p, s, stuck)
        self._cycles += 1
        thing, wall, center, _ = space.gaps(p)
        self._report(t=robot.now, p=p, v=v, lane=move.lane, speed=move.speed, safe=move.safe, straight=self._straight,
                     waiting=wait is not None, stuck=stuck, thing=thing, wall=wall, center=center, people=space.centers,
                     offset=space.offset, noise=space.noise, front=self._front, station=robot.station, whole=view.people, parts=view.parts)
        if self._straight:
            return toward(self._beyond)
        return lambda p, v: steer(p, v, move.lane, move.speed, s, goal, 0.1)[0]

    def _wait(self, move, p, v, margin, level, stuck, way):
        """move が反対側へ移る動きで、その理由が「まだ見ていない所」だけなら、移らずに待つ動きと、見直す道を返す。

        人のまわりは FRESH 秒でまだ見ていない所に戻るので、少し見れば通れることが多い。反対側へ移ると、
        横の動きを打ち消すあいだに人の正面へ来て、体と天井にはさまれる
        """
        last, robot = self._last, self._robot
        if last is None or not leaves(move.lane, last.lane, p):
            return None
        aside = last.lane - p[[0, 2]]
        if v[[0, 2]] @ aside < DRIFT * np.linalg.norm(aside):
            return None
        since = robot.now - self._waited
        if PATIENCE <= since < PATIENCE + FRESH:                                # 見直したばかりなら、続けては待たない
            return None
        seen, a = AllSeen(self.space), (p, v, self._s, self._goal, margin, level, last)
        field = time_to_go(seen, self._s, self._goal, margin, level, stuck)
        hoped = choose(seen, field, *a, descend(field, p))
        if leaves(hoped.lane, last.lane, p):
            return None
        stay = choose(self.space, self._field, *a, way, onward=True)
        if not stay.safe:
            return None
        if since >= PATIENCE:
            self._waited = robot.now
        return stay, hoped.path

    def arrived(self):
        left = (self._goal - self._robot.p[1]) * self._s
        return left < 0 if self._straight else left < 0.05 and np.linalg.norm(self._robot.v) < 0.03

    def fly(self, stopped=lambda: False):
        """着いたら True。時間切れか、stopped() が True になったら False"""
        while self._robot.now < GIVE_UP[self._s] and not stopped():
            policy = self.cycle()
            if policy is None:
                self._robot.follow(lambda p, v: np.zeros(3), 0.2)
                continue
            if self._leave(self.space):
                return True
            self._robot.follow(policy, CYCLE)
            if self.arrived():
                return True
        return False
