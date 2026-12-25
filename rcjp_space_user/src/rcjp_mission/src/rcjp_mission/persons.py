"""見つけた宇宙飛行士の中心を追いかける。ROS に依存しない。

宇宙飛行士はルールの上では動かないが、シミュレータでは少しずつ流れる。枠の番号からはどちらの人かわからないので、
前に見た位置と近いものを同じ人とみなす。
"""
import numpy as np
from scipy.optimize import linear_sum_assignment

from rcjp_mission.stereo import GRID, SPREAD

LIMIT = 2                     # 宇宙飛行士は多くても2人
SAME_PERSON = 0.8             # 前に見た人と同じとみなす距離 [m]
EXTRA_BOX = 0.6               # これより近い2つ目の枠は、同じ人の体の一部とみなす [m]
MEASURE = 0.10                # 測った中心の誤差 [m]
DRIFT = 0.015                 # 流れる速さの初めの幅 [m/s]
DRIFT_CHANGE = 0.0008         # 流れる速さの変わりやすさ [m/s2]
MAX_DRIFT, FORGET = 0.03, 20.0      # 予測に使う速さの上限 [m/s]、見えなくなってから予測を頭打ちにする時間 [s]

_r = np.random.default_rng(0).normal(size=(80, 3))
_BALL = 0.22 * _r / np.linalg.norm(_r, axis=1)[:, None] * np.random.default_rng(1).random((80, 1)) ** (1 / 3)


class _Person:
    def __init__(self, x, now):
        self.x, self.v, self.cov, self.time = x.copy(), np.zeros(3), np.diag([MEASURE ** 2, DRIFT ** 2]), now

    def measure(self, x, now):
        dt = max(now - self.time, 0.0)
        f = np.array([[1, dt], [0, 1.0]])
        cov = f @ self.cov @ f.T + DRIFT_CHANGE ** 2 * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt ** 2]])
        gain = cov[:, 0] / (cov[0, 0] + MEASURE ** 2)
        error = x - (self.x + self.v * dt)
        self.x, self.v = self.x + self.v * dt + gain[0] * error, self.v + gain[1] * error
        self.cov, self.time = cov - np.outer(gain, cov[0]), now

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

    def update(self, view):
        now = view.stamp
        q = (view.origin + view.rays * view.z[..., None])[np.isfinite(view.z) & (view.z < 2.8)]
        q = q[self._wall_distance(q) > 0.14] if len(q) else q
        for j in [j for j, b in self._people.items() if self._gone(view, b.at(now))]:
            del self._people[j]
        for j, x in self._assign(view.people, now, q).items():
            if j in self._people:
                self._people[j].measure(x, now)
            else:
                self._people[j] = _Person(x, now)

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

    def _assign(self, found, now, points):
        """見つけた中心を、覚えている人に割り当てる。返り値は 番号 → 中心"""
        found, known, out = list(found), list(self._people), {}
        left = list(range(len(found)))
        if found and known:
            d = np.array([[np.linalg.norm(c - self._people[j].at(now)) for j in known] for c in found])
            for i, k in zip(*linear_sum_assignment(np.minimum(d, SAME_PERSON))):
                if d[i, k] < SAME_PERSON:
                    out[known[k]] = found[i]
                    left.remove(i)
        for i in left:
            near = [b.at(now) for b in self._people.values()] + list(out.values())
            if near and min(np.linalg.norm(found[i] - x) for x in near) < EXTRA_BOX:
                continue
            if len(points) == 0 or (np.linalg.norm(points - found[i], axis=1) < 0.6).sum() < 40:
                continue                                     # そばに物の点がない。見間違い
            if len(set(self._people) | set(out)) >= LIMIT:   # 8 秒以上見ていない人がいれば入れかえる
                old = [j for j, b in self._people.items() if j not in out and now - b.time > 8.0]
                if not old:
                    continue
                del self._people[old[0]]
            out[min(set(range(9)) - set(self._people) - set(out))] = found[i]
        return out
