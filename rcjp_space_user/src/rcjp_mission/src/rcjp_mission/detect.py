"""YOLO で宇宙飛行士と撮影対象を見つけ、船内での位置を求める。ROS に依存しない。GPU は使わない。

モデル（data/objects.onnx、data/digits.onnx）は、シミュレータの画像で学習した YOLO11n。
"""
import cv2
import numpy as np

from rcjp_mission.stereo import FOCAL, SIZE

CLASSES = ["astronaut", "laptop", "tape", "coke", "ctb", "astrobee"]
ASTRONAUT = 0
# 手前の面から物の中心までの距離と、見かけの大きさから距離を出すときの実際の大きさ [m]
HALF = {"laptop": 0.08, "tape": 0.03, "coke": 0.06, "ctb": 0.20, "astrobee": 0.14, "astronaut": 0.15}
WIDTH = {"laptop": 0.34, "tape": 0.15, "coke": 0.22, "ctb": 0.60, "astrobee": 0.36, "astronaut": 1.2}


class Detection:
    def __init__(self, cls, conf, box):
        self.cls, self.conf, self.box = cls, conf, box       # 種類の番号、確からしさ、枠（x1, y1, x2, y2）

    @property
    def name(self):
        return CLASSES[self.cls]

    @property
    def center(self):
        return (self.box[0] + self.box[2]) / 2, (self.box[1] + self.box[3]) / 2

    @property
    def cut(self):
        """画面の端で切れているか"""
        return min(self.box[:2]) < 4 or max(self.box[2:]) > SIZE - 4


class Yolo:
    def __init__(self, path, conf=0.35, iou=0.5, threads=2):
        import onnxruntime
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads, options.inter_op_num_threads = threads, 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self._session = onnxruntime.InferenceSession(path, options, providers=["CPUExecutionProvider"])
        node = self._session.get_inputs()[0]
        self._name, self._size = node.name, node.shape[2]
        self._conf, self._iou = conf, iou

    def __call__(self, rgb):
        h, w = rgb.shape[:2]
        shrink = cv2.INTER_AREA if self._size < w else cv2.INTER_LINEAR
        x = cv2.resize(rgb, (self._size, self._size), interpolation=shrink)
        x = x.astype(np.float32).transpose(2, 0, 1)[None] / 255
        y = self._session.run(None, {self._name: x})[0][0]
        conf = y[4:].max(0)
        k = conf >= self._conf
        if not k.any():
            return []
        cls, conf = y[4:, k].argmax(0), conf[k]
        b = y[:4, k].T * np.array([w, h, w, h]) / self._size                       # 中心 x, y、幅、高さ
        corner = np.c_[b[:, :2] - b[:, 2:] / 2, b[:, 2:]]
        keep = cv2.dnn.NMSBoxes([list(map(float, r)) for r in corner], [float(c) for c in conf], self._conf, self._iou)
        return [Detection(int(cls[i]), float(conf[i]), tuple(float(v) for v in np.r_[corner[i, :2], corner[i, :2] + corner[i, 2:]]))
                for i in np.array(keep).reshape(-1)]


def surface_depth(depth_map, box):
    """枠の中の物までの奥行き。奥の壁を拾わないよう、手前側の値を使う。測れなければ None"""
    x1, y1, x2, y2 = (v / 2 for v in box)
    w, h = x2 - x1, y2 - y1
    q = depth_map[max(0, int(y1 + 0.2 * h)):int(np.ceil(y2 - 0.2 * h)), max(0, int(x1 + 0.2 * w)):int(np.ceil(x2 - 0.2 * w))]
    q = q[np.isfinite(q)]
    return float(np.percentile(q, 35)) if len(q) >= 6 else None


def locate(found, depth_map, camera):
    """見つけた物の中心の位置（iss_body）と、カメラからの奥行き。camera はカメラの姿勢（iss_body、4x4）。

    2眼で距離を測れないとき（depth_map が None のときも）は、見かけの大きさから距離を出す。
    """
    x1, y1, x2, y2 = found.box
    by_size = WIDTH[found.name] * FOCAL / max(x2 - x1, y2 - y1, 1)
    d = surface_depth(depth_map, found.box) if depth_map is not None else None
    if d is None or (not found.cut and found.cls != ASTRONAUT and not 0.45 * by_size < d < 2.2 * by_size):
        d = by_size
    d += HALF[found.name]
    u, v = found.center
    return (camera @ np.array([d, d * (SIZE / 2 - u) / FOCAL, d * (SIZE / 2 - v) / FOCAL, 1]))[:3], d


def astronaut_center(found, depth_map, camera, wall_distance):
    """宇宙飛行士の中心（採点で使う点）の位置（iss_body）。距離を測れる点が足りなければ None

    枠の中の点から壁の点を除き、その重心を 0.30 m 奥へずらす。見えるのは体の手前側だけなので、
    ずらさないと手前に寄る。保存した40場面での誤差は、1.5 m 以内の人で中央値 0.16 m、9割が 0.28 m 以内。
    """
    x1, y1, x2, y2 = (int(max(0, v) / 2) for v in found.box)
    row, col = np.mgrid[y1:max(y1 + 1, min(SIZE // 2, y2)):2, x1:max(x1 + 1, min(SIZE // 2, x2)):2]
    d = depth_map[row, col]
    ok = np.isfinite(d) & (d > 0.25) & (d < 3.2)
    if not ok.any():
        return None
    mid, f = SIZE / 4 - 0.5, FOCAL / 2
    p = np.stack([d, (mid - col) / f * d, (mid - row) / f * d], -1)[ok]
    p = p[wall_distance(p @ camera[:3, :3].T + camera[:3, 3]) > 0.14]
    if len(p) <= 20:
        return None
    p = p[abs(p[:, 0] - np.median(p[:, 0])) < 0.6].mean(0)
    return camera[:3, :3] @ (p * (1 + 0.30 / np.linalg.norm(p))) + camera[:3, 3]
