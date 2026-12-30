"""カメラの画像の解析。2眼の距離、宇宙飛行士と撮影対象の検出、箱の番号。ROS に依存しない。"""
import cv2
import numpy as np

# ===== 2眼の距離 =====
# 2眼カメラは機体の +Y を向く。見る向きに立つと /camera_right が左の目、/camera_left が右の目になる。

SIZE = 800                                         # 画像の大きさ [画素]
FOCAL = SIZE / 2 / np.tan(1.3962634 / 2)           # 焦点距離 [画素]。視野は 80 度
BASELINE = 0.05                                    # 2つの目の間隔 [m]
DISPARITIES = 64
DEPTH_FACTOR = FOCAL / 2 * BASELINE                # 奥行き = DEPTH_FACTOR / 視差（半分の大きさの画像で）
NEAR, SPECK = 17, 600                              # 視差が NEAR 画素より大きい（0.70 m より近い）のに、広さが SPECK 画素以下なら見間違い

GRID = 72                                          # 地図に使う点の数（縦横）
SPREAD = 0.83                                      # 画面の中心から端の点までの、奥行き1あたりの広がり
_A = np.linspace(-SPREAD, SPREAD, GRID)
SIDE, RISE = np.meshgrid(_A, _A)
_COL = np.round(SIZE / 4 - 0.5 - FOCAL / 2 * SIDE).astype(int)
_ROW = np.round(SIZE / 4 - 0.5 - FOCAL / 2 * RISE).astype(int)

_clahe = cv2.createCLAHE(3.0, (8, 8))
_matcher = cv2.StereoSGBM_create(0, DISPARITIES, 5, 8 * 25, 32 * 25, 1, 0, 10, 50, 2, cv2.STEREO_SGBM_MODE_SGBM_3WAY)

# カメラの位置と向き（機体の座標。x 前・y 左・z 上）
RIGHT_CAMERA = np.array([[0, -1, 0, -0.025], [1, 0, 0, 0.14], [0, 0, 1, 0], [0, 0, 0, 1.0]])
MAIN_CAMERA = np.array([[1, 0, 0, 0.14], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def _prepare(rgb):
    gray = cv2.resize(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    gray = _clahe.apply(cv2.GaussianBlur(gray, (3, 3), 0))      # 船内は暗いので、模様を強めてから合わせる
    return cv2.copyMakeBorder(gray, 0, 0, DISPARITIES, 0, cv2.BORDER_REPLICATE)


def without_specks(d):
    """視差（1/16 画素）から、目の前に浮いた小さなかたまりを除く。真っ黒で模様のない所を、2眼が見間違えたもの"""
    solid = d.copy()
    cv2.filterSpeckles(solid, 0, SPECK, 2 * 16)              # となりとの差が 2 画素以内の広がりを、ひとかたまりとみなす
    return np.where((d > NEAR * 16) & (solid == 0), 0, d)


def depth(right, left):
    """/camera_right を基準にした奥行き [m]（半分の大きさ）。測れない所は nan"""
    d = without_specks(_matcher.compute(_prepare(right), _prepare(left))[:, DISPARITIES:]).astype(np.float32) / 16
    return np.where(d > 0.5, DEPTH_FACTOR / np.maximum(d, 0.01), np.nan)


class View:
    """ある時刻に2眼カメラで見えたもの。地図はこれだけを使うので、試験場と本物で同じ形にする。"""

    def __init__(self, stamp, origin, front, left, up, z, people, parts=()):
        self.stamp = stamp                                   # 撮った時刻 [s]
        self.origin, self.front, self.left, self.up = origin, front, left, up      # カメラの位置と向き（iss_body）
        self.z = z                                           # 奥行き（GRID × GRID、測れない所は nan）
        self.rays = front + SIDE[..., None] * left + RISE[..., None] * up          # 奥行き1あたりの向き
        self.people = people                                 # 全身が写った宇宙飛行士の中心のリスト（iss_body）
        self.parts = parts                                   # 画面の端で切れて写った人の、見えた部分から求めた中心のリスト

    @classmethod
    def from_depth(cls, stamp, body, depth_map, people=(), parts=()):
        """body: 撮った時刻の機体の姿勢（iss_body、4x4）"""
        c = body @ RIGHT_CAMERA
        z = depth_map[_ROW, _COL].astype(float)
        z[z < 0.3] = np.nan                                  # 30 cm より近い所の値は使わない
        return cls(stamp, c[:3, 3], c[:3, 0], c[:3, 1], c[:3, 2], z, list(people), list(parts))

    def shifted(self, d):
        """位置のずれを直した写し"""
        return View(self.stamp, self.origin + d, self.front, self.left, self.up, self.z, [x + d for x in self.people],
                    [x + d for x in self.parts])

    def restamped(self, stamp):
        """時刻だけを替えた写し"""
        return View(stamp, self.origin, self.front, self.left, self.up, self.z, self.people, self.parts)


# ===== YOLO での検出 =====
# モデル（data/objects.onnx、data/digits.onnx）は、シミュレータの画像で学習した YOLO11n。
# coke は学習から外した。モデルの出力に番号だけが残っているので、並びはそのままにする。指示されたら、学習していない物として撮る。

CLASSES = ["astronaut", "laptop", "tape", "coke", "ctb", "astrobee", "unknown"]      # モデルが答えるのは、unknown の手前まで
ASTRONAUT, UNTRAINED, UNKNOWN = 0, 3, 6      # UNTRAINED は coke の番号。UNKNOWN は、学習していない物（floating.py で見つける）
# 手前の面から物の中心までの距離と、見かけの大きさから距離を出すときの実際の大きさ [m]。大きさは、位置のわかっている
# 画像の枠に合わせた値。全体が写っていれば、出した距離は本当の 0.8〜1.3 倍に収まる（向きによって見かけが変わるため）
HALF = {"laptop": 0.08, "tape": 0.03, "ctb": 0.20, "astrobee": 0.14, "astronaut": 0.15}
WIDTH = {"laptop": 0.43, "tape": 0.16, "ctb": 0.68, "astrobee": 0.43, "astronaut": 1.2}


def class_of(name):
    """指示に書かれた可搬対象の名前から、種類の番号を返す。学習していない物なら UNKNOWN、名前がなければ None"""
    known = (i for i, c in enumerate(CLASSES) if i not in (ASTRONAUT, UNTRAINED, UNKNOWN) and c in name.lower())
    return next(known, UNKNOWN if name else None)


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

    def inside(self, other):
        """面積の7割以上が、other の枠に入っているか"""
        side = np.minimum(self.box[2:], other.box[2:]) - np.maximum(self.box[:2], other.box[:2])
        return np.prod(np.maximum(side, 0)) > 0.7 * np.prod(np.subtract(self.box[2:], self.box[:2]))

    def nearest_center(self, point):
        """端で切れた物の中心がありえる画面上の範囲のうち、point にいちばん近い点。

        物は切れた側の外へ続いているので、中心は、見えている枠の中ほどか、それより切れた側にある。
        """
        out = []
        for low, high, x in zip(self.box[:2], self.box[2:], point):
            before, after, middle = low < 4, high > SIZE - 4, (low + high) / 2
            low = -np.inf if before else middle if after else low
            high = np.inf if after else middle if before else high
            out.append(float(np.clip(x, low, high)))
        return tuple(out)


class Yolo:
    """ignore は、答えに使わない種類の番号"""

    def __init__(self, path, conf=0.35, iou=0.5, threads=2, ignore=()):
        import onnxruntime
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads, options.inter_op_num_threads = threads, 1
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self._session = onnxruntime.InferenceSession(path, options, providers=["CPUExecutionProvider"])
        node = self._session.get_inputs()[0]
        self._name, self._size = node.name, node.shape[2]
        self._conf, self._iou, self._ignore = conf, iou, ignore

    def __call__(self, rgb):
        h, w = rgb.shape[:2]
        shrink = cv2.INTER_AREA if self._size < w else cv2.INTER_LINEAR
        x = cv2.resize(rgb, (self._size, self._size), interpolation=shrink)
        x = x.astype(np.float32).transpose(2, 0, 1)[None] / 255
        y = self._session.run(None, {self._name: x})[0][0]
        for c in self._ignore:
            y[4 + c] = 0.0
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


# ===== 箱の番号 =====

CROP = 320


def number_crop(rgb, box, margin=1.12):
    """枠のまわりを、番号を読む YOLO の大きさに切り出す"""
    center = ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
    scale = CROP / (max(box[2] - box[0], box[3] - box[1]) * margin)
    a = np.array([[scale, 0, CROP / 2 - scale * center[0]], [0, scale, CROP / 2 - scale * center[1]]])
    return cv2.warpAffine(rgb, a, (CROP, CROP), flags=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)


def join_digits(digits):
    """数字の枠を、並びごとにつないで [(文字列, 確からしさの合計)] にする。確からしい順"""
    d = sorted(digits, key=lambda x: x.box[0])
    size = [x.box[3] - x.box[1] for x in d]
    used, out = set(), []
    for i in range(len(d)):
        if i in used:
            continue
        line = [i]
        used.add(i)
        while True:
            a, best = line[-1], None
            for b in range(len(d)):
                dx, dy = d[b].center[0] - d[a].center[0], d[b].center[1] - d[a].center[1]
                big = max(size[a], size[b])
                if b not in used and 0 < dx < 1.5 * big and abs(dy) < 0.9 * big and 0.5 < size[b] / size[a] < 2:
                    if best is None or dx < best[0]:
                        best = (dx, b)
            if best is None:
                break
            line.append(best[1])
            used.add(best[1])
        out.append(("".join(str(d[k].cls) for k in line), sum(d[k].conf for k in line)))
    return sorted(out, key=lambda x: -x[1])


def number_score(reads, want):
    """読めた文字列が、指示の番号 want（4文字）にどれだけ合うか。合えば正、ほかの番号なら負

    箱を斜めから見ると、隣の面の数字がつながって5文字以上になる。続いた4文字のどこかが合えばよい。
    """
    best = 0.0
    for text, conf in reads:
        if len(text) < 3:
            continue
        n, sure = min(len(text), 4), conf / len(text)
        hit = max(sum(a == b for a, b in zip(text[i:i + n], want[k:]))
                  for i in range(len(text) - n + 1) for k in range(4 - n + 1))
        v = n / 4 * sure if hit == n else -(n - hit) / 4 * sure
        if abs(v) > abs(best):
            best = v
    return best
