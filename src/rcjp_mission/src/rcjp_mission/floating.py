"""名前を知らない物の候補。2眼で測った点のうち、船内の形から離れて浮いているかたまりを覚える。ROS に依存しない。座標は iss_body。

名前が合っているかは確かめられないので、確かな順に撮って報告してみる（報告の失敗に減点はない）。
"""
import numpy as np
from scipy import ndimage

from rcjp_mission.camera import DEPTH_FACTOR, FOCAL, SIZE
from rcjp_mission.control import carried
from rcjp_mission.world import nearest_wall, wall_gap

LOW, HIGH = np.array([9.8, -11.45, 3.4]), np.array([12.2, -7.7, 6.1])     # 可搬対象がありうる範囲。y < -11.5 は点検エリアの外で、窓の奥を物と見間違える
NEAR, FAR = 0.3, 2.6          # 使う点の奥行き [m]。遠いと、壁の測り違いが増える
NOISE = 0.25 / DEPTH_FACTOR   # 奥行きの誤差は、奥行きの2乗にこれをかけた値 [m]（2眼の誤差は 0.25 画素）
OFF_WALL, SIGMAS = 0.09, 2.5  # 壁からこの距離 [m] に、誤差のこの倍数を足したより離れた点を、浮いているとみなす
CELL = 0.06                   # 点をかたまりにまとめる升目 [m]
AREA = 0.004                  # かたまりの見かけの面積の下限 [m2]
BIG = 0.45                    # これより大きいかたまりは、測り違いのことが多い [m]
SAME = 0.20                   # 同じ物とみなす距離 [m]
FADE = 5.0                    # 古い観測ほど軽くする時間 [s]。物は船内を流れる
VIEW = np.tan(np.radians(38)) # 2眼の視野（40 度）より少し狭い範囲
MOSTLY = 0.5                  # 見えるはずの回数の、この割合以上で見えた物だけを候補にする
# 固定されていない物が、宇宙空間に対しても天井（-z）へ流れる速さ [m/s] と、止まったときの壁から中心まで [m]。飛行16回のうち14回で
# 17〜20 mm/s、2回は約 9.5 mm/s（コーラ缶）。遅いときは天井側へ行きすぎて見積もるが、撮影位置が遠くなるより安全
RISE, REST = 0.017, 0.12
_V, _U = np.mgrid[1:SIZE // 2:2, 1:SIZE // 2:2]
_MIDDLE, _F = SIZE / 4 - 0.5, FOCAL / 2


class _Walls:
    """升目ごとの、いちばん近い壁の点。1点ずつ探すと遅いので、壁に近い点を先に除くのに使う"""

    def __init__(self, size=0.04):
        self._size = size
        axes = [np.arange(lo, hi, size) + size / 2 for lo, hi in zip(LOW, HIGH)]
        cells = np.stack(np.meshgrid(*axes, indexing="ij"), -1)
        self._point = nearest_wall(cells.reshape(-1, 3)).reshape(cells.shape)

    def __call__(self, p):
        return self._point[tuple(((p - LOW) / self._size).astype(int).T)]


_walls = _Walls()


def _off_wall(p, z, rays, wall):
    """壁の点 wall からの距離と、奥行きの誤差のうち壁に垂直な分。壁を斜めに見るほど、誤差は響かない"""
    r = p - wall
    d = np.linalg.norm(r, axis=1)
    return d, NOISE * z * z * abs((rays * r).sum(1)) / np.maximum(d, 1e-6)


def blobs(depth_map, camera):
    """奥行きの画像から、浮いているかたまりの [(中心, 面積, カメラからの距離, 差し渡し, 壁からの離れ方が誤差の何倍か)]"""
    z = depth_map[_V, _U]
    k = np.isfinite(z) & (z > NEAR) & (z < FAR)
    z = z[k].astype(float)
    rays = np.stack([np.ones(len(z)), (_MIDDLE - _U[k]) / _F, (_MIDDLE - _V[k]) / _F], 1) @ camera[:3, :3].T
    p = camera[:3, 3] + rays * z[:, None]
    k = ((p > LOW) & (p < HIGH)).all(1)
    p, z, rays = p[k], z[k], rays[k]
    wall = _walls(p)
    d, error = _off_wall(p, z, rays, wall)                   # 升目の点までの距離は、本当の壁までの距離より短くならない
    k = d > OFF_WALL + 0.8 * SIGMAS * error
    p, z, rays, wall = p[k], z[k], rays[k], wall[k]
    if not len(p):
        return []
    close = d[k] < 0.25                                      # 離れた点は、升目の値で足りる
    wall[close] = nearest_wall(p[close])
    d, error = _off_wall(p, z, rays, wall)
    k = d > OFF_WALL + SIGMAS * error
    p, z, sure = p[k], z[k], d[k] / (0.04 + error[k])
    if not len(p):
        return []
    i = np.floor((p - LOW) / CELL).astype(int)
    count = np.zeros(np.ceil((HIGH - LOW) / CELL).astype(int), int)
    np.add.at(count, tuple(i.T), 1)
    label, n = ndimage.label(count >= 2, np.ones((3, 3, 3)))
    label = label[tuple(i.T)]
    area = np.bincount(label, z * z, n + 1) * (2 / _F) ** 2
    area[0] = 0.0
    out = []
    for j in np.flatnonzero(area > AREA):
        q = p[label == j]
        c = np.median(q, 0)
        far = np.linalg.norm(c - camera[:3, 3])
        size = np.ptp(np.percentile(q, (5, 95), axis=0), 0).max()
        c = c + 0.05 * (c - camera[:3, 3]) / far             # 見えるのは手前の面。中心は少し奥にある
        out.append((c, float(area[j]), float(far), float(size), float(sure[label == j].mean())))
    return out


class Float:
    """浮いている物1つ"""

    def __init__(self, p, far, stamp):
        self.p, self.weight, self.far = p.copy(), 0.0, far   # far は、いちばん遠くから見えた距離
        self.count, self.chances = 0, 0                      # 見えた回数と、見えるはずだった回数
        self.last, self.number = stamp, 0.0                  # number は、番号を読んだ物（vision.Thing）と同じに扱うため
        self._size, self._sure, self._known = 0.0, 0.0, 0.0
        self.tries, self.tried = 0, None                     # 撮ってみた回数と、最後に狙った位置

    size = property(lambda self: self._size / self.count)
    known = property(lambda self: self._known / self.count)  # 学習した物の枠に入っていた度合い
    ratio = property(lambda self: min(1.0, self.count / max(self.chances, 1)))

    @property
    def strong(self):
        """すぐ撮りに行ってよいほど確かか。5_3（2026-12-30）では、本当の物は 31 以上、測り違いは 15 未満だった"""
        return self.score >= 18

    @property
    def score(self):
        return min(self.count, 25) ** 0.5 * self._sure / self.count * self.ratio * (1.0 if self.size < BIG else 0.5)

    def see(self, p, far, size, sure, known, stamp):
        w = 1 / far ** 2
        self.weight *= np.exp(-max(stamp - self.last, 0.0) / FADE)
        self.p = (self.p * self.weight + p * w) / (self.weight + w)
        self.weight, self.count = self.weight + w, self.count + 1
        self.far, self.last = max(self.far, far), max(stamp, self.last)
        self._size, self._sure, self._known = self._size + size, self._sure + sure, self._known + known


class Floats:
    def __init__(self):
        self.all = []

    def carry(self, then, now):
        """きぼうの姿勢が then から now に変わった分だけ、船内で動かす"""
        for t in self.all:
            t.p = carried(t.p, then, now)
            if t.tried is not None:
                t.tried = carried(t.tried, then, now)

    def add(self, found, boxes, camera, stamp):
        """found は blobs の結果、boxes は学習した物の [(枠, 確からしさ)]"""
        things = list(self.all)
        for t in things:
            x, y, z = (t.p - camera[:3, 3]) @ camera[:3, :3]
            t.chances += 0.4 < x < min(t.far, FAR - 0.1) and max(abs(y), abs(z)) < VIEW * x
        for p, _, far, size, sure in found:
            x, y, z = (p - camera[:3, 3]) @ camera[:3, :3]
            u, v = SIZE / 2 - FOCAL * y / x, SIZE / 2 - FOCAL * z / x
            known = max((c for b, c in boxes if b[0] - 10 < u < b[2] + 10 and b[1] - 10 < v < b[3] + 10), default=0.0)
            near = [t for t in things if np.linalg.norm(t.p - p) < SAME + 0.04 * far]
            if near:
                t = min(near, key=lambda t: np.linalg.norm(t.p - p))
            else:
                t = Float(p, far, stamp)
                t.chances = 1
                things.append(t)
            t.see(p, far, size, sure, known, stamp)
        self.all = [t for t in things if t.tries or t.chances < 20 or t.ratio > 0.2]

    def candidates(self, least=4):
        """least 回以上見えた物を、確かな順に返す"""
        return sorted((t for t in self.all if t.count >= least and t.ratio >= MOSTLY), key=lambda t: -t.score)

    def solid(self):
        """よける物に加えてよいほど、確かな物。壁のそばは測り違いが多く、道のじゃまにもならないので除く"""
        return [t for t in self.candidates(8) if t.ratio >= 0.7 and t.size < BIG and t._sure / t.count > 4
                and wall_gap(t.p[None])[0] > 0.3]
