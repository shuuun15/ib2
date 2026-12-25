"""2眼カメラの画像から、画面の各点までの距離を求める。ROS に依存しない。

2眼カメラは機体の +Y を向く。見る向きに立つと /camera_right が左の目、/camera_left が右の目になる。
"""
import cv2
import numpy as np

SIZE = 800                                         # 画像の大きさ [画素]
FOCAL = SIZE / 2 / np.tan(1.3962634 / 2)           # 焦点距離 [画素]。視野は 80 度
BASELINE = 0.05                                    # 2つの目の間隔 [m]
DISPARITIES = 64
DEPTH_FACTOR = FOCAL / 2 * BASELINE                # 奥行き = DEPTH_FACTOR / 視差（半分の大きさの画像で）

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


def depth(right, left):
    """/camera_right を基準にした奥行き [m]（半分の大きさ）。測れない所は nan"""
    d = _matcher.compute(_prepare(right), _prepare(left))[:, DISPARITIES:].astype(np.float32) / 16
    return np.where(d > 0.5, DEPTH_FACTOR / np.maximum(d, 0.01), np.nan)


class View:
    """ある時刻に2眼カメラで見えたもの。地図はこれだけを使うので、試験場と本物で同じ形にする。"""

    def __init__(self, stamp, origin, front, left, up, z, people):
        self.stamp = stamp                                   # 撮った時刻 [s]
        self.origin, self.front, self.left, self.up = origin, front, left, up      # カメラの位置と向き（iss_body）
        self.z = z                                           # 奥行き（GRID × GRID、測れない所は nan）
        self.rays = front + SIDE[..., None] * left + RISE[..., None] * up          # 奥行き1あたりの向き
        self.people = people                                 # 見つけた宇宙飛行士の中心のリスト（iss_body）

    @classmethod
    def from_depth(cls, stamp, body, depth_map, people=()):
        """body: 撮った時刻の機体の姿勢（iss_body、4x4）"""
        c = body @ RIGHT_CAMERA
        z = depth_map[_ROW, _COL].astype(float)
        z[z < 0.3] = np.nan                                  # 30 cm より近い物は、視差の上限を超えて測れない
        return cls(stamp, c[:3, 3], c[:3, 0], c[:3, 1], c[:3, 2], z, list(people))

    def shifted(self, d):
        """位置のずれを直した写し"""
        return View(self.stamp, self.origin + d, self.front, self.left, self.up, self.z, [x + d for x in self.people])

    def restamped(self, stamp):
        """時刻だけを替えた写し"""
        return View(stamp, self.origin, self.front, self.left, self.up, self.z, self.people)
