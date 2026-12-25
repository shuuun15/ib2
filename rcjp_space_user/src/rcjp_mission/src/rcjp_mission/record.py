"""飛行の記録。あとで原因を調べられるように、1行に1つの JSON で残す。"""
import json
import os
import time

import numpy as np


def plain(x):
    """numpy の値を、JSON に書ける形にする"""
    if isinstance(x, np.ndarray):
        return [plain(v) for v in x.tolist()]
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (float, np.floating)):
        return round(float(x), 4) if np.isfinite(x) else None
    if isinstance(x, np.integer):
        return int(x)
    return x


class Record:
    def __init__(self, folder, clock):
        folder = os.path.expanduser(folder)
        os.makedirs(folder, exist_ok=True)
        self.path = os.path.join(folder, time.strftime("%Y%m%d_%H%M%S.jsonl"))
        self._file, self._clock = open(self.path, "w", buffering=1), clock

    def __call__(self, kind, **values):
        line = {"kind": kind, "clock": round(self._clock(), 3), **{k: plain(v) for k, v in values.items()}}
        self._file.write(json.dumps(line, ensure_ascii=False) + "\n")
