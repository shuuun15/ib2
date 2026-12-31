"""船内モデルを水平に切り、監視画面の平面図の線にする。./ib2 monitor が動かす。使い方: .venv/bin/python floorplan.py <jpm.dae> <floor.json>"""
import json
import os
import sys

import numpy as np
import trimesh

ORIGIN = [10.9358938, -2.3364698, 4.8505872]     # モデルの原点の、シミュレータの中での位置 [m]
HEIGHT, SHORT = 4.9, 0.03                        # 切る高さと、描かない短い線の長さ [m]

model, out = sys.argv[1:]
cuts = []
for mesh in trimesh.load(model).dump():          # まとめてから切ると線が欠けるので、部品ごとに切る
    mesh.apply_translation(ORIGIN)
    cuts.append(trimesh.intersections.mesh_plane(mesh, [0, 0, 1], [0, 0, HEIGHT]).reshape(-1, 2, 3)[:, :, :2])
lines = np.vstack(cuts)
lines = lines[np.linalg.norm(lines[:, 1] - lines[:, 0], axis=1) > SHORT]
with open(out + ".part", "w") as f:
    json.dump(lines.round(3).tolist(), f)
os.replace(out + ".part", out)
