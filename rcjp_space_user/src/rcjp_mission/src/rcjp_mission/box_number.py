"""箱（CTB）の番号を読む。ROS に依存しない。"""
import cv2
import numpy as np

CROP = 320


def crop(rgb, box, margin=1.12):
    """枠のまわりを、番号を読む YOLO の大きさに切り出す"""
    center = ((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
    scale = CROP / (max(box[2] - box[0], box[3] - box[1]) * margin)
    a = np.array([[scale, 0, CROP / 2 - scale * center[0]], [0, scale, CROP / 2 - scale * center[1]]])
    return cv2.warpAffine(rgb, a, (CROP, CROP), flags=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR)


def join(digits):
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


def score(reads, want):
    """読めた文字列が、指示の番号 want（4文字）にどれだけ合うか。合えば正、ほかの番号なら負"""
    best = 0.0
    for text, conf in reads:
        if len(text) < 3:
            continue
        text = text[:4]
        hit = max(sum(a == b for a, b in zip(text, want[k:])) for k in range(4 - len(text) + 1))
        n = len(text)
        v = n / 4 * conf / n if hit == n else -(n - hit) / 4 * conf / n
        if abs(v) > abs(best):
            best = v
    return best
