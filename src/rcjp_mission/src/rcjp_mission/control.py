"""位置と向きの計算と、自前の制御。ROS に依存しない。"""
import numpy as np


class RobotError(Exception):
    """機体を動かせない。"""


class Stopped(Exception):
    """停止を頼まれた。"""


# ===== 位置と向きの計算 =====
# 座標は2つある。採点と経路の計算は iss_body、機体の制御は dock_body（ドックが原点、+x が点検エリアの方向）を使う。
# 四元数はすべて x, y, z, w の順。

DOCK = np.array([10.9358938, -3.3864698, 4.1205872])        # dock_body の原点（iss_body）
ISS_FROM_DOCK = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])   # 向きの変換。逆向きの変換も同じ行列


def dock_to_iss(p):
    return DOCK + turn_frame(p)


def iss_to_dock(p):
    return turn_frame(np.asarray(p, float) - DOCK)


def turn_frame(v):
    """速度や向きを、iss_body と dock_body の間で移しかえる（どちら向きでも同じ計算）。"""
    v = np.asarray(v, float)
    return np.stack([-v[..., 1], -v[..., 0], -v[..., 2]], -1)


def unit(v):
    return v / max(np.linalg.norm(v), 1e-9)


def conj(q):
    return np.r_[-q[:3], q[3]]


def multiply(a, b):
    return np.r_[a[3] * b[:3] + b[3] * a[:3] + np.cross(a[:3], b[:3]), a[3] * b[3] - a[:3] @ b[:3]]


def matrix(q):
    x, y, z = q[:3]
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * q[3] * k + 2 * k @ k


def quaternion(m):
    """回転行列から四元数へ（いちばん大きい成分から求める）"""
    d = np.r_[m[0, 0] - m[1, 1] - m[2, 2], m[1, 1] - m[0, 0] - m[2, 2], m[2, 2] - m[0, 0] - m[1, 1], np.trace(m)]
    i = int(d.argmax())
    s = 2 * np.sqrt(1 + d[i])
    w = np.array([m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1]])
    if i == 3:
        return np.r_[w / s, s / 4]
    return np.r_[[s / 4 if j == i else (m[i, j] + m[j, i]) / s for j in range(3)], w[i] / s]


def angle_between(a, b):
    """2つの四元数の向きの差 [rad]"""
    return 2 * np.arccos(min(1.0, abs(float(np.dot(a, b)) / np.linalg.norm(a) / np.linalg.norm(b))))


def stereo_facing(f):
    """2眼カメラ（body の +Y）が iss_body の向き f を見る、機体の向き（dock_body の四元数）"""
    y = unit(turn_frame(f))
    x = np.cross(y, [0, 0, 1.0])
    x = unit(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0, 0])
    return quaternion(np.stack([x, y, np.cross(x, y)], 1))


def main_facing(f):
    """正面カメラ（body の +X）が iss_body の向き f を見る、機体の向き（dock_body の四元数）"""
    x = unit(turn_frame(f))
    y = np.cross([0, 0, 1.0], x)
    y = unit(y) if np.linalg.norm(y) > 1e-6 else np.array([0, 1.0, 0])
    return quaternion(np.stack([x, y, np.cross(x, y)], 1))


def carried(p, then, now):
    """宇宙空間に止まっている点 p（iss_body。3 か N x 3）が、きぼうが動いたあとに船内で見える位置。

    then と now は、宇宙空間でのきぼうの姿勢（4x4。Robot.station）。どちらかがわからなければ、動かさない
    """
    if then is None or now is None:
        return p
    m = np.linalg.inv(now) @ then
    return p @ m[:3, :3].T + m[:3, 3]


def pose(p, q):
    """dock_body での位置と向きから、iss_body での姿勢（4x4）を作る。"""
    m = np.eye(4)
    m[:3, :3] = ISS_FROM_DOCK @ matrix(q)
    m[:3, 3] = dock_to_iss(p)
    return m


# ===== 自前の制御 =====
# 標準の制御（ctl_only）と同じ式と係数を使う。違うのは、なめらかに動く目標（位置、速度、向き）を自分で作り、
# その目標に追従する点だけ。位置と向きはすべて dock_body。

MASS, INERTIA = 3.216, 0.0136                               # 質量 [kg]、慣性 [kg m2]
KP, KD, KP_ATT, KD_ATT = 0.6219, 1.1152, 2.6181, 3.2361     # 標準の制御の係数（ctl.yaml）
FAN = 0.06                                                  # ファン1つが出せる最大の力 [N]
# 機体の X, Y, Z に力 1 N、トルク 1 Nm を出すとき、いちばん強く回るファンの力 [N]（ctl.yaml の Wp, Wm）
FORCE_FAN = np.array([0.3315, 0.6027, 0.4911])
TORQUE_FAN = np.array([19.8198, 13.1935, 7.3257])

VMAX = 0.20       # 速さの上限 [m/s]
ACC = 0.016       # 加速の上限 [m/s2]
WMAX = 0.25       # 向きを変える速さの上限 [rad/s]
PASSING = 0.15    # 止まらずに抜ける点は、ここまで近づいたら次へ向かう [m]
TURN_SHARE = 0.3  # 向きを変えるのに使う、ファンの力の割合


def turn_acc(axis):
    """機体の axis（単位ベクトル）まわりに向きを変えるときの、加速の上限 [rad/s2]"""
    return TURN_SHARE * FAN / INERTIA / (np.abs(axis) @ TORQUE_FAN)


def spend(most, *parts):
    """速度を変える量 parts（互いに直角）を、先に書いたものから順に、合わせた大きさが most になるまで足す"""
    out, rest = 0.0, most ** 2
    for d in parts:
        n = np.linalg.norm(d, axis=-1)
        k = np.minimum(1.0, np.sqrt(rest) / np.maximum(n, 1e-12))
        out, rest = out + d * k[..., None], np.maximum(rest - (k * n) ** 2, 0.0)
    return out


def toward(goal):
    """goal へまっすぐ向かい、着いたら止まる動き。0.1 秒ごとに呼ぶ。goal、位置、速度は、いくつか並べて（n x 3）渡してもよい。

    加速は、止まるための減速、横へそれる速さを消すこと、前へ進むことの順に使う。前へ進むほうを先にすると、
    角を曲がるときや着くときに行きすぎる。goal から離れているときは、離れる速さも横の速さと同じように先に消す。
    """
    def policy(p, v):
        e = goal - p
        d = np.linalg.norm(e, axis=-1, keepdims=True)
        u = e / np.maximum(d, 1e-9)
        ahead, most = (v * u).sum(-1, keepdims=True), ACC * 0.1
        change = np.minimum(VMAX, np.sqrt(2 * 0.73 * ACC * d)) * np.clip(d / 0.02, 0, 1) - ahead
        astray = np.maximum(ahead, 0) * u - v                                   # 横へそれる速さと、離れる速さを消す分
        step = spend(most, np.minimum(change, 0) * u, astray, np.maximum(change, 0) * u)
        full = np.linalg.norm(step, axis=-1, keepdims=True) > 0.999 * most
        return v + step * np.where(full, 2, 1)                                  # 2倍は、次の指令まで同じ加速を続けるため
    return policy


def course(p, v, goal):
    """位置 p、速度 v から toward(goal) で飛ぶと通る位置。今から 0.5 秒ごとに、着くまで（長くても 40 秒先まで）。

    goal をいくつか並べて（n x 3）渡すと、全部が着くまでの位置（時刻 x n x 3）を返す
    """
    policy, out = toward(goal), []
    for k in range(400):
        dv = policy(p, v) - v
        v = v + dv * np.minimum(1.0, ACC * 0.1 / np.maximum(np.linalg.norm(dv, axis=-1, keepdims=True), 1e-9))
        p = p + v * 0.1
        if k % 5 == 4:
            out.append(p)
            if np.all((np.linalg.norm(goal - p, axis=-1) < 0.03) & (np.linalg.norm(v, axis=-1) < 0.02)):
                break
    return np.array(out)


class Pilot:
    def __init__(self, acc=ACC, wmax=WMAX):
        self.acc, self.wmax = acc, wmax
        self.reset(np.zeros(3), np.array([0, 0, 0, 1.0]))

    def reset(self, p, q, v=(0, 0, 0)):
        """今の状態を目標の始まりにする。動いているときは速度も渡すと、なめらかに引きつげる。"""
        self.p, self.v, self.a = np.array(p, float), np.array(v, float), np.zeros(3)
        self.q, self.w = np.array(q, float), np.zeros(3)
        self.v_cmd, self.q_cmd, self.t = np.zeros(3), self.q.copy(), None

    def command(self, v, q=None):
        """めざす速度と向き。加速と回転の限界は update が守る。"""
        v = np.asarray(v, float)
        self.v_cmd = v * min(1.0, VMAX / max(np.linalg.norm(v), 1e-9))
        if q is not None:
            self.q_cmd = np.asarray(q, float)

    def update(self, t, p, v, q, w):
        """時刻 t での機体の状態から、機体に出す力 [N] とトルク [Nm] を返す（どちらも機体の座標）。50 Hz で呼ぶ。"""
        dt = min(max(t - self.t, 0.0), 0.1) if self.t is not None else 0.0
        self.t = t
        self._move(dt)
        self._turn(dt)

        acc = self.a - KP * (p - self.p) - KD * (v - self.v)
        force = matrix(q).T @ acc * MASS
        force *= min(1.0, 0.9 * FAN / max(np.abs(force) @ FORCE_FAN, 1e-9))

        e = multiply(conj(self.q), q)
        rate = -2 * KP_ATT / KD_ATT * np.sign(e[3]) * e[:3] + matrix(e).T @ self.w
        torque = KD_ATT * INERTIA * (rate - w)
        torque *= min(1.0, 0.4 * FAN / max(np.abs(torque) @ TORQUE_FAN, 1e-9))
        return force, torque

    def _move(self, dt):
        dv = self.v_cmd - self.v
        n = np.linalg.norm(dv)
        # 指令に届いたあとも加速の項が残ると行きすぎるので、1周期（0.02 秒）で届くなら、その分だけにする
        self.a = dv * min(1.0, self.acc * 0.02 / n) / 0.02 if n > 1e-6 else np.zeros(3)
        self.v = self.v + self.a * dt
        self.p = self.p + self.v * dt

    def _turn(self, dt):
        e = multiply(conj(self.q), self.q_cmd)
        e = e if e[3] >= 0 else -e
        angle = 2 * np.arccos(np.clip(e[3], -1, 1))
        if angle < 1e-4:
            self.w = np.zeros(3)
            return
        axis = e[:3] / np.linalg.norm(e[:3])
        limit = turn_acc(axis)
        rate = min(self.wmax, np.sqrt(2 * limit * angle), max(self.w @ axis, 0.0) + limit * dt)
        self.w = axis * rate
        half = rate * dt / 2
        self.q = multiply(self.q, np.r_[axis * np.sin(half), np.cos(half)])
        self.q /= np.linalg.norm(self.q)
