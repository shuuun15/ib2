"""飛びながら作る船内の地図と、見つけた宇宙飛行士。ROS に依存しない。座標は iss_body。"""
import os

import numpy as np
from scipy import ndimage
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree

from rcjp_mission.camera import DEPTH_FACTOR, GRID, SPREAD
from rcjp_mission.control import carried

# ===== 宇宙飛行士を追いかける =====
# 宇宙飛行士はルールの上では動かないが、シミュレータではきぼうが動くので船内を流れ、2人目は自分でもゆっくり動く。
# 枠の番号からはどちらの人かわからないので、前に見た位置と近いものを同じ人とみなす。
#
# すぐそばの人は、腕や足だけが画面の端に写る。そこから求めた中心は 1 m 近くずれるので、全身が写ったことのある人には使わない。

LIMIT = 2                     # 宇宙飛行士は多くても2人
SAME_PERSON = 0.8             # 前に見た人と同じとみなす距離 [m]
EXTRA_BOX = 0.6               # これより近い2つ目の枠は、同じ人の体の一部とみなす [m]
LIMB = 1.5                    # 端で切れて写った手足から求めた「中心」が、本当の中心から離れうる距離 [m]
MEASURE = 0.10                # 測った中心の誤差 [m]
DRIFT = 0.005                 # きぼうの動き（carry で動かす分）のほかに、その人が動く速さの幅 [m/s]。2人目で毎秒 7 mm
DRIFT_CHANGE = 0.0008         # その速さの変わりやすさ [m/s2]
MAX_DRIFT, FORGET = 0.01, 20.0      # 予測に使う速さの上限 [m/s]、見えなくなってから予測を頭打ちにする時間 [s]

_r = np.random.default_rng(0).normal(size=(80, 3))
_BALL = 0.22 * _r / np.linalg.norm(_r, axis=1)[:, None] * np.random.default_rng(1).random((80, 1)) ** (1 / 3)


class _Person:
    def __init__(self, x, now, whole):
        self.x, self.v, self.cov = x.copy(), np.zeros(3), np.diag([MEASURE ** 2, DRIFT ** 2])
        self.time = self.seen = now                          # 位置を測った時刻と、体のどこかが写った時刻
        self.whole = whole                                   # 全身が写ったときの値か。手足だけから求めた値なら False

    def measure(self, x, now):
        dt = max(now - self.time, 0.0)
        f = np.array([[1, dt], [0, 1.0]])
        cov = f @ self.cov @ f.T + DRIFT_CHANGE ** 2 * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        gain = cov[:, 0] / (cov[0, 0] + MEASURE ** 2)
        error = x - (self.x + self.v * dt)
        self.x, self.v = self.x + self.v * dt + gain[0] * error, self.v + gain[1] * error
        self.cov, self.time, self.seen = cov - np.outer(gain, cov[0]), now, now

    def at(self, t):
        dt = max(t - self.time, 0.0)
        slow = min(1.0, MAX_DRIFT / max(np.linalg.norm(self.v), 1e-9))
        return self.x + self.v * slow * FORGET * (1 - np.exp(-dt / FORGET))


class Persons:
    def __init__(self, wall_distance):
        self._wall_distance = wall_distance
        self._people = {}

    def centers(self, t):
        """番号 → 時刻 t での中心"""
        return {j: b.at(t) for j, b in self._people.items()}

    def carry(self, then, now):
        """きぼうの姿勢が then から now に変わった分だけ、見えていない人も船内で動かす"""
        for b in self._people.values():
            b.x = carried(b.x, then, now)

    def update(self, view):
        now, used, new = view.stamp, {}, []                  # used: この画面の枠と結びついた人の番号 → 枠から求めた中心
        for j in [j for j, b in self._people.items() if self._gone(view, b.at(now))]:
            del self._people[j]
        for found, whole in ((view.people, True), (view.parts, False)):       # 全身が写った枠を先に結びつける
            for x, j in self._match(found, whole, used, now):
                if j is None:
                    new.append((x, whole))
                    continue
                used[j], b = x, self._people[j]
                if whole and not b.whole:                    # 手足から求めた値は捨てる
                    self._people[j] = _Person(x, now, True)
                elif b.whole and not whole:                  # 手足からは、まだそこにいることだけがわかる
                    b.seen = now
                else:
                    b.measure(x, now)
        q = (view.origin + view.rays * view.z[..., None])[np.isfinite(view.z) & (view.z < 2.8)]
        q = q[self._wall_distance(q) > 0.14] if len(q) else q
        for x, whole in new:
            self._add(x, whole, now, used, q)

    def _match(self, found, whole, used, now):
        """枠から求めた中心と、いちばん合う人の番号（知らない人なら None）の組。1つの画面では、1人に枠を1つだけ結びつける"""
        free, out = [j for j in self._people if j not in used], [None] * len(found)
        if len(found) and free:
            far = np.array([SAME_PERSON if whole and self._people[j].whole else LIMB for j in free])
            d = np.array([[np.linalg.norm(c - self._people[j].at(now)) for j in free] for c in found])
            for i, k in zip(*linear_sum_assignment(np.minimum(d, far))):
                if d[i, k] < far[k]:
                    out[i] = free[k]
        return zip(found, out)

    def _add(self, x, whole, now, used, points):
        """だれとも結びつかなかった枠を、新しい人として覚える"""
        near = [b.at(now) for b in self._people.values()] + list(used.values())
        if near and min(np.linalg.norm(x - c) for c in near) < EXTRA_BOX:
            return
        if len(points) == 0 or (np.linalg.norm(points - x, axis=1) < 0.6).sum() < 40:
            return                                           # そばに物の点がない。見間違い
        if len(self._people) >= LIMIT:                       # 8 秒以上見ていない人がいれば入れかえる
            old = [j for j, b in self._people.items() if j not in used and now - b.seen > 8.0]
            if not old:
                return
            del self._people[old[0]]
        j = min(set(range(9)) - set(self._people))
        self._people[j], used[j] = _Person(x, now, whole), x

    @staticmethod
    def _gone(view, center):
        """いるはずの場所の向こうまで見通せたか"""
        r = _BALL + center - view.origin
        dz, dl, du = r @ view.front, r @ view.left, r @ view.up
        inside = (dz > 0.3) & (dz < 2.2) & (abs(dl) < 0.78 * dz) & (abs(du) < 0.78 * dz)
        if inside.mean() <= 0.4:
            return False
        dz, dl, du = dz[inside], dl[inside], du[inside]
        j, i = (np.round((v / dz + SPREAD) / (2 * SPREAD) * (GRID - 1)).astype(int) for v in (dl, du))
        ok = (j >= 1) & (j <= GRID - 2) & (i >= 1) & (i <= GRID - 2)
        i, j = np.clip(i, 1, GRID - 2), np.clip(j, 1, GRID - 2)
        z = np.nan_to_num(view.z, nan=0.0)
        return (ok & (np.minimum(z[i - 1, j - 1], z[i + 1, j + 1]) > dz + 0.20)).mean() > 0.8


# ===== 3D の地図 =====
# 船内を 7 cm の升目に分ける。升目は y, x, z の順に並べる（機体の前後だけを切り出して計算するため）。

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data")
RADIUS = 0.10                                                # 機体の半径 [m]
CELL, LOW = 0.07, np.array([9.85, -9.50, 3.73])              # 升目の大きさと、地図の端
NX, NY = 31, 84                                              # 左右（上下も同じ）と前後の升目の数
LAYER = NX * NX
SHAPE, STRIDE = np.array([NX, NY, NX]), np.array([NX, LAYER, 1])
Y = LOW[1] + (np.arange(NY) + 0.5) * CELL                    # 層ごとの y

_axes = [LOW[i] + (np.arange(SHAPE[i]) + 0.5) * CELL for i in range(3)]
CELLS = np.stack(np.meshgrid(*_axes, indexing="ij"), -1).transpose(1, 0, 2, 3).reshape(-1, 3)      # 升目の中心
_wall = cKDTree(np.load(os.path.join(DATA, "wall.npy")))
_distance, _nearest = _wall.query(CELLS)
WALL_POINT = _wall.data[_nearest]                            # 升目ごとの、いちばん近い壁の点
_label = ndimage.label((_distance > RADIUS).reshape(NY, NX, NX))[0]
INSIDE = (_label == _label[NY // 2, NX // 2, NX // 2]).ravel()      # 船内の、機体の中心が入れる升目

CENTER_KEEP = 0.52            # 宇宙飛行士の中心からの距離。採点の 0.40 m に、中心の誤差の分 0.12 m を足す
REACH = 1.25                  # 宇宙飛行士の中心から手足の先までの距離 [m]
FRESH = 6.0                   # 人のまわりで「何もない」を信じる時間 [s]
OWN_BALL = 0.24               # 機体のまわりで、カメラに写らなくても空いているとみなす半径 [m]
UNSEEN_KEEP = 0.12            # まだ見ていない所から離す距離 [m]
DOCK_SIDE = -4.0              # これよりドック側には、人も物も来ない。遠い壁の手前に測り違いの点が浮くので、物とみなさない
AT_ONCE = 0.9                 # カメラからこれより近い物は、1枚に写っただけで物とみなす [m]。すぐ横を通りすぎる物は、1枚にしか写らないことがある
BACK, AHEAD = 0.8, 3.4        # 経路の計算に使う範囲。機体の後ろと前 [m]


def wall_distance(q):
    """壁までの距離。0.2 m より遠ければ inf"""
    return _wall.query(q, distance_upper_bound=0.2)[0]


def wall_gap(q):
    return _wall.query(q)[0]


def nearest_wall(q):
    """いちばん近い壁の点"""
    return _wall.data[_wall.query(q)[1]]


def cell(q):
    return np.clip(((q - LOW) / CELL).astype(int), 0, SHAPE - 1) @ STRIDE


class SpaceMap:
    def __init__(self, p, now):
        self.people = Persons(wall_distance)
        self.now = now
        self.points, self.owner, self.hits = np.zeros((0, 3)), np.zeros(0, int), np.zeros(0)      # 物の点、だれの体か、見えた回数
        self.once = np.zeros(0)                              # 2枚目を待つ点なら、写った時刻。ほかは -inf
        self._empty = True                                   # まだ1枚も見ていないか
        self._station = None                                 # 物の点と宇宙飛行士の位置が、いつのきぼうの姿勢に合わせてあるか
        self.offset = np.zeros(3)                            # 見えた物の位置のずれ（壁の見え方から求める）
        self.noise = 0.25                                    # 2眼の誤差 [画素]
        self.trust, self.keep = 1.0, 1.0                     # 「見えた」を信じる時間と、見ていない所から離す距離の倍率
        open_ends = (CELLS[:, 1] > -4.3) | (CELLS[:, 1] < -8.85)      # 人が入らない両端は、初めから空いているとみなす
        self.known = np.where(open_ends | (np.linalg.norm(CELLS - p, axis=1) < 0.36), 1e9, -1e9)      # 何もないと最後に確かめた時刻

    def again(self, p, now):
        """帰りに使う新しい地図。見えた物だけを引きつぐ。帰りの始めは、撮った物が機体の真横にあって写らないため。
        人は自分でも動くので、見直す"""
        out, k = SpaceMap(p, now), self.owner < 0
        out.points, out.owner, out.hits, out.once, out._station = self.points[k], self.owner[k], self.hits[k], self.once[k], self._station
        return out

    # --- 見えたものを入れる ---

    def add(self, view, now, p, station):
        """view: 2眼で見えたもの、now: 今の時刻、p: 今の機体の位置、station: 宇宙空間でのきぼうの姿勢（Robot.station）"""
        self.now = now
        self.points = carried(self.points, self._station, station)        # 見えていないあいだも、物と人は船内を流れる
        self.people.carry(self._station, station)
        self._station = station
        self.known[(np.linalg.norm(CELLS - p, axis=1) < OWN_BALL) & (self.known < 1e8)] = now
        ok = np.isfinite(view.z)
        near = ok & (view.z < min(3.0, np.sqrt(0.12 * DEPTH_FACTOR / self.noise)))      # 誤差が 12 cm に収まる距離まで使う
        z, rays = view.z[near], view.rays[near]
        q = (view.origin + view.rays * np.nan_to_num(view.z)[..., None])[near] - self.offset
        c = cell(q)
        r = q - WALL_POINT[c]
        d = np.linalg.norm(r, axis=1)
        slant = abs((rays * r).sum(1)) / np.maximum(d, 1e-6)
        self._align(q, z, rays, r, d)

        origin = view.origin - self.offset
        self._track(view)
        self._clear(view, origin, now)
        thing = (d > 0.05 + 3 * self._error(z) * slant) & INSIDE[c] & (q[:, 1] < DOCK_SIDE)
        self._store(q[thing], (z[thing] < AT_ONCE) | self._empty, now)
        self._empty = False

    def _error(self, z):
        return z * z * self.noise / DEPTH_FACTOR             # 奥行きの誤差 [m]

    def _align(self, q, z, rays, r, d):
        """壁の見え方から、位置のずれ（左右と上下）と2眼の誤差を求める。前後のずれは壁からはわからない"""
        w = (d < 0.16) & (z > 0.7)
        if w.sum() <= 300:
            return
        side = abs(q[:, 0] - 10.936) > abs(q[:, 2] - 4.82)
        for axis, k in ((0, w & side), (2, w & ~side)):
            if k.sum() > 80:
                e = np.median(r[k, axis])
                spread = np.median(abs(r[k, axis] - e) / (z[k] ** 2 * np.maximum(abs(rays[k, axis]), 0.3)))
                self.noise = np.clip(0.8 * self.noise + 0.2 * 1.48 * spread * DEPTH_FACTOR, 0.2, 0.7)
                self.offset[axis] += 0.3 * e

    def _track(self, view):
        self.people.update(view.shifted(-self.offset))

    def _project(self, view, origin, p):
        """点 p が画面のどこに、どの奥行きで写るはずか"""
        r = p - origin
        dz = r @ view.front
        w = np.maximum(dz, 0.05)
        a, b = (r @ view.left) / w, (r @ view.up) / w
        ok = (dz > 0.05) & (abs(a) < SPREAD - 0.005) & (abs(b) < SPREAD - 0.005)
        i, j = (np.clip(np.round((v + SPREAD) / (2 * SPREAD) * (GRID - 1)), 0, GRID - 1).astype(int) for v in (b, a))
        return dz, ok, i, j

    def _clear(self, view, origin, now):
        """奥まで見通せた所から、物の点を消し、何もないと書きこむ"""
        z = np.nan_to_num(view.z, nan=0.0)
        if len(self.points):
            dz, ok, i, j = self._project(view, origin, self.points)
            self.hits = np.where(ok & (z[i, j] - dz > 2.5 * self._error(z[i, j]) + 0.05), self.hits - 1.5, self.hits)
            k = self.hits > 0
            self.points, self.owner, self.hits, self.once = self.points[k], self.owner[k], self.hits[k], self.once[k]
        dz, ok, i, j = self._project(view, origin, CELLS)
        self.known[ok & (self.known < 1e8) & (dz < 2.8) & (z[i, j] - dz > 1.5 * self._error(z[i, j]) + 0.02)] = now

    def _store(self, q, sure, now):
        """物の点 q を足す。3.5 cm より細かい重なりは1つにまとめ、見えた回数を足す。sure は、1枚で物とみなす点か"""
        owner = np.full(len(q), -1)
        centers = self.people.centers(now)
        if centers and len(q):
            ids = sorted(centers)
            d = np.stack([np.linalg.norm(q - centers[j], axis=1) for j in ids], 1)
            owner = np.where(d.min(1) < REACH, np.array(ids)[d.argmin(1)], -1)
        points = np.concatenate([q, self.points])
        owner = np.concatenate([owner, self.owner])
        hits = np.concatenate([np.ones(len(q)), self.hits])
        once = np.concatenate([np.where(sure, -np.inf, now), self.once])
        key = np.round((points - LOW) / 0.035).astype(int) @ np.array([10 ** 6, 10 ** 3, 1])
        _, first, inverse = np.unique(key, return_index=True, return_inverse=True)
        self.points, self.owner = points[first], owner[first]
        self.hits = np.minimum(np.bincount(inverse.ravel(), hits), 6)
        self.once = self._merged(once, inverse.ravel(), len(first))

    @staticmethod
    def _merged(once, group, n):
        """点を n 個の組にまとめたときの once。写った時刻の違う点が混じる組は、2枚以上に写っている"""
        low, high = np.full(n, np.inf), np.full(n, -np.inf)
        np.minimum.at(low, group, once)
        np.maximum.at(high, group, once)
        return np.where(low < high, -np.inf, low)

    # --- 経路の計算に使う ---

    def prepare(self, p, s):
        """機体のまわり（進む向き s の前後）の升目ごとに、いちばん近い物と、まだ見ていない所を求めておく。"""
        self.start = p.copy()
        k = np.clip((np.sort([p[1] - BACK * s, p[1] + AHEAD * s]) - LOW[1]) // CELL, 0, NY).astype(int)
        self.first, self.last = int(k[0]), int(k[1]) + int(k[1] < NY)
        w = slice(self.first * LAYER, self.last * LAYER)
        n = w.stop - w.start
        self.thing, self.is_body = np.full((len(CELLS), 3), 99.0), np.zeros(len(CELLS))

        i = np.floor((self.points - LOW) / CELL).astype(int)
        k = ((i >= 0) & (i < SHAPE)).all(1) & (i[:, 1] >= self.first) & (i[:, 1] < self.last)
        c, points, hits, body = i[k] @ STRIDE - w.start, self.points[k], self.hits[k], (self.owner[k] >= 0) * 1.0
        # 2点以上ある所を物とみなす。2眼は、天井の手すりなどを1枚だけ手前に測り違えることがあるので、離れて現れた遠い所は
        # 2枚目を待つ。近い所、確かな物の隣（輪郭）、片道の最初の1枚（待つと、何もないとして通路を選ぶ）は待たない
        filled = np.bincount(c, hits, minlength=n) >= 2
        sure = filled & np.isneginf(self._merged(self.once[k], c, n))
        filled &= ndimage.binary_dilation(sure.reshape(-1, NX, NX), np.ones((3, 3, 3))).ravel()
        if filled.any():
            count = np.maximum(np.bincount(c, minlength=n), 1)
            near = self._nearest(filled)
            for a in range(3):
                self.thing[w, a] = (np.bincount(c, points[:, a], minlength=n) / count)[near]
            self.is_body[w] = (np.bincount(c, body, minlength=n) / count)[near]

        self.centers = list(self.people.centers(self.now).values())
        unseen = (self.known < -1e8) & INSIDE
        for x in self.centers:                               # 人のまわりは流れてくるので、最近見た所だけを信じる
            unseen |= (np.linalg.norm(CELLS - x, axis=1) < REACH) & (self.known < self.now - FRESH * self.trust) & INSIDE
        self.unseen_distance, self.unseen_cell = np.ones(len(CELLS)), np.zeros((len(CELLS), 3))
        u = unseen[w]
        if u.any():
            d, i = ndimage.distance_transform_edt(~u.reshape(-1, NX, NX), return_indices=True)
            self.unseen_distance[w] = d.ravel() * CELL
            self.unseen_cell[w] = CELLS[w][(i[0] * LAYER + i[1] * NX + i[2]).ravel()]

    @staticmethod
    def _nearest(filled):
        i = ndimage.distance_transform_edt(~filled.reshape(-1, NX, NX), return_distances=False, return_indices=True)
        return (i[0] * LAYER + i[1] * NX + i[2]).ravel()

    def gaps(self, q):
        """機体が q にいるときの、物まで・壁まで・宇宙飛行士の中心（CENTER_KEEP の外）までの隙間と、まだ見ていない所に近すぎるか"""
        c = cell(q)
        thing = np.linalg.norm(q - self.thing[c], axis=-1) - RADIUS
        wall = np.where(INSIDE[c], np.linalg.norm(q - WALL_POINT[c], axis=-1), 0.0) - RADIUS
        center = np.full(thing.shape, 9.0)
        for x in self.centers:
            center = np.minimum(center, np.linalg.norm(q - x, axis=-1) - CENTER_KEEP)
        keep = np.interp(np.linalg.norm(q - self.start, axis=-1), [0.3, 0.6], [0.075, max(UNSEEN_KEEP * self.keep, 0.075)])
        return thing, wall, center, self.unseen_distance[c] < keep
