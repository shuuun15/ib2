"""位置と向きの計算。ROS に依存しない。

座標は2つある。採点と経路の計算は iss_body、機体の制御は dock_body（ドックが原点、+x が点検エリアの方向）を使う。
四元数はすべて x, y, z, w の順。
"""
import numpy as np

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


def pose(p, q):
    """dock_body での位置と向きから、iss_body での姿勢（4x4）を作る。"""
    m = np.eye(4)
    m[:3, :3] = ISS_FROM_DOCK @ matrix(q)
    m[:3, 3] = dock_to_iss(p)
    return m
