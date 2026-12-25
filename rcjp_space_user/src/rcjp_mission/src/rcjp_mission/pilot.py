"""自前の制御。止まらずに飛ぶために、力とトルクを計算する。ROS に依存しない。

標準の制御（ctl_only）と同じ式と係数を使う。違うのは、なめらかに動く目標（位置、速度、向き）を自分で作り、
その目標に追従する点だけ。位置と向きはすべて dock_body。
"""
import numpy as np

from rcjp_mission.geometry import conj, matrix, multiply

MASS, INERTIA = 3.216, 0.0136                               # 質量 [kg]、慣性 [kg m2]
KP, KD, KP_ATT, KD_ATT = 0.6219, 1.1152, 2.6181, 3.2361     # 標準の制御の係数（ctl.yaml）
FAN = 0.06                                                  # ファン1つが出せる最大の力 [N]
# 機体の X, Y, Z に力 1 N、トルク 1 Nm を出すとき、いちばん強く回るファンの力 [N]（ctl.yaml の Wp, Wm）
FORCE_FAN = np.array([0.3315, 0.6027, 0.4911])
TORQUE_FAN = np.array([19.8198, 13.1935, 7.3257])

VMAX = 0.20       # 速さの上限 [m/s]
ACC = 0.016       # 加速の上限 [m/s2]
WMAX = 0.25       # 向きを変える速さの上限 [rad/s]
TURN_SHARE = 0.3  # 向きを変えるのに使う、ファンの力の割合


def turn_acc(axis):
    """機体の axis（単位ベクトル）まわりに向きを変えるときの、加速の上限 [rad/s2]"""
    return TURN_SHARE * FAN / INERTIA / (np.abs(axis) @ TORQUE_FAN)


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
