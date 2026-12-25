"""飛びながら作る3Dの地図。物がある所と、何もないと確かめた所を覚える。ROS に依存しない。座標は iss_body。

船内を 7 cm の升目に分ける。升目は y, x, z の順に並べる（機体の前後だけを切り出して計算するため）。
"""
import os

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from rcjp_mission.persons import Persons
from rcjp_mission.stereo import DEPTH_FACTOR, GRID, SPREAD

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
BACK, AHEAD = 0.8, 3.4        # 経路の計算に使う範囲。機体の後ろと前 [m]


def wall_distance(q):
    """壁までの距離。0.2 m より遠ければ inf"""
    return _wall.query(q, distance_upper_bound=0.2)[0]


def wall_gap(q):
    return _wall.query(q)[0]


def cell(q):
    return np.clip(((q - LOW) / CELL).astype(int), 0, SHAPE - 1) @ STRIDE


class SpaceMap:
    def __init__(self, p, now):
        self.people = Persons(wall_distance)
        self.now = now
        self.points, self.owner, self.hits = np.zeros((0, 3)), np.zeros(0, int), np.zeros(0)      # 物の点、だれの体か、見えた回数
        self.offset = np.zeros(3)                            # 見えた物の位置のずれ（壁の見え方から求める）
        self.noise = 0.25                                    # 2眼の誤差 [画素]
        self.trust, self.keep = 1.0, 1.0                     # 「見えた」を信じる時間と、見ていない所から離す距離の倍率
        open_ends = (CELLS[:, 1] > -4.3) | (CELLS[:, 1] < -8.85)      # 人が入らない両端は、初めから空いているとみなす
        self.known = np.where(open_ends | (np.linalg.norm(CELLS - p, axis=1) < 0.36), 1e9, -1e9)      # 何もないと最後に確かめた時刻

    # --- 見えたものを入れる ---

    def add(self, view, now, p):
        """view: 2眼で見えたもの、now: 今の時刻、p: 今の機体の位置"""
        self.now = now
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
        thing = (d > 0.05 + 3 * self._error(z) * slant) & INSIDE[c]
        self._store(q[thing], now)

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
            self.points, self.owner, self.hits = self.points[k], self.owner[k], self.hits[k]
        dz, ok, i, j = self._project(view, origin, CELLS)
        self.known[ok & (self.known < 1e8) & (dz < 2.8) & (z[i, j] - dz > 1.5 * self._error(z[i, j]) + 0.02)] = now

    def _store(self, q, now):
        """物の点を足す。3.5 cm より細かい重なりは1つにまとめ、見えた回数を足す"""
        owner = np.full(len(q), -1)
        centers = self.people.centers(now)
        if centers and len(q):
            ids = sorted(centers)
            d = np.stack([np.linalg.norm(q - centers[j], axis=1) for j in ids], 1)
            owner = np.where(d.min(1) < REACH, np.array(ids)[d.argmin(1)], -1)
        points = np.concatenate([q, self.points])
        owner = np.concatenate([owner, self.owner])
        hits = np.concatenate([np.ones(len(q)), self.hits])
        key = np.round((points - LOW) / 0.035).astype(int) @ np.array([10 ** 6, 10 ** 3, 1])
        _, first, inverse = np.unique(key, return_index=True, return_inverse=True)
        self.points, self.owner = points[first], owner[first]
        self.hits = np.minimum(np.bincount(inverse.ravel(), hits), 6)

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
        filled = np.bincount(c, hits, minlength=n) >= 2      # 2回以上見えた所だけを物とみなす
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
