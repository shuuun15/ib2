#!/usr/bin/env python3
"""RoboCup@Space の配置（competition_<試行>_<ステージ>.yaml）を、公式の部品だけで作り、飛ばせる配置かを確かめる。

作る:   new_stage.py --out <フォルダ> [--stage 1|2|3] [--trial N] [--seed N]
確かめる: new_stage.py --check <yaml> [<yaml> …]
合格した配置だけを書き出す。不合格があれば終了コード 1。
"""
import argparse
import itertools
import os
import random
import re
import sys

import numpy as np
import trimesh
import yaml
from scipy.spatial import cKDTree

REPO = os.path.expanduser(os.environ.get("RCJP_REPO", "~/erasers_ws/ib2/int-ball2_simulator/rcjp_space_2026"))
CODE = os.path.expanduser(os.environ.get("RCJP_CODE", "~/erasers_ws/ib2/src/rcjp_mission/src"))
WORK = os.path.expanduser(os.environ.get("RCJP_WORK", "~/claude_ws/ib2/2026-12-24_obstacle-avoidance-design"))
MODELS = REPO + "/score_manager/models/"
CONFIG = REPO + "/score_manager/config/"
SHIP = np.array([10.9358938, -2.3364698, 4.8505872])     # 船内モデル jpm.dae を置く位置（iss.urdf）
REACH = 0.94                                             # 競技プログラムが撮影を報告する距離 [m]（採点は 1.0）
KEEP = 0.15                                              # 撮影位置を、物と人の表面から離す距離 [m]

sys.path.insert(0, CODE)
from rcjp_mission.spots import Room  # noqa: E402  競技プログラムと同じ撮影位置の候補を使う

RULES = yaml.safe_load(open(CONFIG + "rules.yaml"))["rules"]["search_points"]
FIXED = RULES["fixed"]["name"]
PORTABLE = RULES["portable_objects"]["name"]
PERSONS = RULES["human_templates"]["name"]
OFFICIAL = [yaml.safe_load(open(CONFIG + "competition_%d_%d.yaml" % (t, s)))["competition"] for t in (1, 2) for s in (1, 2, 3)]
CACHE = {}


def mesh(path):
    m = trimesh.load(path)
    return m.to_geometry() if isinstance(m, trimesh.Scene) else m


def placed(m, position, rotation, before=None):
    m = trimesh.Trimesh(m.vertices, m.faces, process=False)
    pose = trimesh.transformations.euler_matrix(*rotation)
    pose[:3, 3] = position
    m.apply_transform(pose if before is None else pose @ before)
    return m


FLIP = trimesh.transformations.euler_matrix(np.pi, 0, 0)


def thing(name):
    """可搬物を、初期位置に置いた形"""
    if name not in CACHE:
        c, folder = RULES["portable_objects"][name], MODELS + "portable_objects/meshes/"
        before = FLIP
        if name.startswith("ctb"):
            m = mesh(folder + "%s/%s.dae" % (name.upper(), name.upper()))
            m.apply_scale(0.3)
        elif name == "coke":
            m, before = mesh(folder + c["model_folder"]), None
            m.apply_scale(2)
        elif name.startswith("astrobee"):
            d, before = folder + "astrobee_freeflyer/meshes/", None
            parts = [mesh(d + "body.dae")]
            for f in ("pmc", "pmc_bumper", "pmc_skin_"):
                q = mesh(d + f + ".dae")
                parts.append(q.copy())
                q.apply_transform(trimesh.transformations.euler_matrix(0, 3.14, 3.14))
                parts.append(q)
            m = trimesh.util.concatenate([trimesh.Trimesh(p.vertices, p.faces, process=False) for p in parts])
        else:
            m = mesh(folder + c["model_folder"])
        CACHE[name] = placed(m, c["position"], c["rotation"], before)
    return CACHE[name]


def person(who, pos):
    if (who, pos) not in CACHE:
        c = RULES["human_obstacles"][pos]
        m = mesh(MODELS + "human_obstacles/meshes/" + RULES["human_templates"][who]["model_folder"])
        CACHE[who, pos] = placed(m, c["position"], c["rotation"], FLIP)
    return CACHE[who, pos]


def ship():
    if "ship" not in CACHE:
        m = mesh(WORK + "/data/jpm.dae")
        CACHE["ship"] = m.triangles + SHIP
    return CACHE["ship"]


def near(tris, low, high):
    return tris[((tris.max(1) > low) & (tris.min(1) < high)).all(1)]


def hit(start, end, tris, chunk=300000):
    """線分 start→end が三角形に当たるか"""
    out = np.zeros(len(start), bool)
    if not len(tris):
        return out
    a, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    normal, step = np.cross(e1, e2), max(1, chunk // len(tris))
    for i in range(0, len(start), step):
        d, s = (end - start)[i:i + step, None], start[i:i + step, None] - a[None]
        det, q = -(d * normal).sum(-1), np.cross(s, d)
        with np.errstate(all="ignore"):
            t, u, v = (s * normal).sum(-1) / det, (e2 * q).sum(-1) / det, -(e1 * q).sum(-1) / det
        out[i:i + step] = ((abs(det) > 1e-12) & (t > 1e-4) & (t < 0.999) & (u >= 0) & (v >= 0) & (u + v <= 1)).any(1)
    return out


def crossing(key, m):
    """物の辺が、船内の面を横切る本数（0 なら食い込んでいない）"""
    if ("cross", key) not in CACHE:
        e = m.vertices[m.edges_unique]
        if len(e) > 6000:
            e = e[np.random.default_rng(0).choice(len(e), 6000, replace=False)]
        CACHE["cross", key] = int(hit(e[:, 0], e[:, 1], near(ship(), *m.bounds)).sum())
    return CACHE["cross", key]


def surface(key, m, n=1500):
    if ("surface", key) not in CACHE:
        CACHE["surface", key] = trimesh.sample.sample_surface(m, n, seed=0)
    return CACHE["surface", key]


def view(target, others, people):
    """対象を撮れる位置の数と、そこから表面が見える割合の最大"""
    centre = np.array(RULES["portable_objects"][target]["position"])
    q = Room().points
    q = q[np.linalg.norm(q - centre, axis=1) <= REACH]
    solid = [(target, thing(target))] + [(n, thing(n)) for n in others] + [(k, person(*k)) for k in people]
    for key, m in solid:
        q = q[cKDTree(surface(key, m)[0]).query(q)[0] >= KEEP]
    if not len(q):
        return 0, 0.0
    rng = np.random.default_rng(0)
    q_some = q[rng.choice(len(q), min(120, len(q)), replace=False)]
    m = thing(target)
    points, face = surface(target, m)
    i = rng.choice(len(points), 60, replace=False)
    points, normals = points[i], m.face_normals[face[i]]
    a, b = np.repeat(q_some, 60, 0), np.tile(points, (len(q_some), 1))
    facing = ((a - b) * np.tile(normals, (len(q_some), 1))).sum(1) > 0
    walls = [near(ship(), centre - REACH - 0.2, centre + REACH + 0.2)] + [thing(n).convex_hull.triangles for n in others]
    blocked = np.ones(len(a), bool)
    blocked[facing] = hit(a[facing], (b + (a - b) * 0.004)[facing], np.concatenate(walls))
    seen = (~blocked).reshape(len(q_some), 60).sum(1) / np.maximum(facing.reshape(len(q_some), 60).sum(1), 1)
    return len(q), float(seen.max())


def check(c, stage, show=True):
    """配置 c（competition の辞書）を確かめる。返り値は不合格の理由のリスト"""
    bad, notes = [], []
    target, dummies = c.get("portable_object_name"), c.get("dummy_objects") or []
    if set(c) != set(OFFICIAL[0]):
        return ["項目が公式の配置と違う: %s" % (set(c) ^ set(OFFICIAL[0]))]
    things = [target, *dummies]
    if c["fixed_object_name"] not in FIXED or any(n not in PORTABLE for n in things):
        return ["rules.yaml にない名前がある: %s %s" % (c["fixed_object_name"], things)]
    if len(dummies) != 2 or len(set(things)) != 3:
        bad.append("ダミーは2個で、対象と重ならないこと: %s" % things)
    people = [(who, pos) for pos, who in c["human_assignments"].items() if who not in ("", "null", None)]
    if len(people) != stage - 1:
        bad.append("ステージ%dの宇宙飛行士は%d人（この配置は%d人）" % (stage, stage - 1, len(people)))
    n = crossing(target, thing(target))
    if n and target in [o["portable_object_name"] for o in OFFICIAL]:       # coke は公式でも対象で、撮れている
        notes.append("撮影対象 %s は船内の面に食い込んでいる（%d本。公式の配置でも対象にしている）" % (target, n))
    elif n:
        bad.append("撮影対象 %s が船内の面に食い込んでいる（横切る辺 %d本）" % (target, n))
    for d in dummies:
        n = crossing(d, thing(d))
        if n:
            used = any(d in [o["portable_object_name"], *o["dummy_objects"]] for o in OFFICIAL)
            notes.append("ダミー %s は壁に食い込んでいる（%d本。公式の配置で%s）" % (d, n, "も使っている" if used else "は使っていない"))
    for who, pos in people:
        n = crossing((who, pos), person(who, pos))
        if n:
            bad.append("%s を %s に置くと壁に食い込む（横切る辺 %d本）" % (who, pos, n))
    solid = [(x, thing(x)) for x in things] + [((who, pos), person(who, pos)) for who, pos in people]
    for (i, a), (j, b) in itertools.combinations(solid, 2):
        gap = cKDTree(surface(i, a)[0]).query(surface(j, b)[0])[0].min()
        if gap < 0.02:
            bad.append("%s と %s が重なる（表面の間隔 %.2f m）" % (i, j, gap))
    count, best = view(target, dummies, people)
    notes.append("撮影位置の候補 %d（%.2f m 以内）、表面が見える割合の最大 %.0f%%" % (count, REACH, 100 * best))
    if not count:
        bad.append("競技プログラムの撮影候補が、%s の %.2f m 以内に1つもない" % (target, REACH))
    elif best < 0.5:
        bad.append("どの撮影位置からも、%s の表面が半分以上見えない" % target)
    if show:
        print("  対象 %s + %s、ダミー %s、人 %s" % (c["fixed_object_name"], target, dummies, people))
        for line in notes:
            print("  ・" + line)
        for line in bad:
            print("  NG " + line)
    return bad


def draw(stage, rng):
    fixed, things = rng.choice(FIXED), rng.sample(PORTABLE, 3)
    who = {"human_pos_1": "", "human_pos_2": ""}
    for pos in rng.sample(list(who), stage - 1):
        who[pos] = rng.choice(PERSONS)
    return dict(fixed_object_name=fixed, fixed_object_display_name=fixed, portable_object_name=things[0],
                portable_object_display_name=things[0], portable_object_tf=things[0], human_pos_1_tf="obj_2",
                human_pos_2_tf="obj_3", dummy_objects=things[1:], human_assignments=who, time_limit=900)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", nargs="+", metavar="YAML")
    ap.add_argument("--out", metavar="DIR")
    ap.add_argument("--stage", type=int, choices=(1, 2, 3))
    ap.add_argument("--trial", type=int)
    ap.add_argument("--seed", type=int)
    args = ap.parse_args()
    if args.check:
        failed = 0
        for f in args.check:
            m = re.search(r"competition_(\d+)_([123])\.yaml$", f)
            if not m:
                sys.exit("ファイル名は competition_<試行>_<ステージ>.yaml にする: " + f)
            print(os.path.basename(f))
            ok = not check(yaml.safe_load(open(f))["competition"], int(m.group(2)))
            failed += not ok
            print("  => " + ("合格" if ok else "不合格"))
        sys.exit(1 if failed else 0)
    if not args.out:
        ap.error("--out か --check が要る")
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(10 ** 6)
    rng = random.Random(seed)
    stage = args.stage or rng.choice((1, 2, 3))
    trial = args.trial or next(t for t in itertools.count(3)
                               if not os.path.exists("%s/competition_%d_%d.yaml" % (args.out, t, stage)))
    if trial < 3:
        ap.error("試行 1、2 は公式の配置。3以上にする")
    same = [(o["fixed_object_name"], o["portable_object_name"], o["human_assignments"]) for o in OFFICIAL]
    for attempt in range(1, 41):
        c = draw(stage, rng)
        if (c["fixed_object_name"], c["portable_object_name"], c["human_assignments"]) in same or check(c, stage, show=False):
            continue
        os.makedirs(args.out, exist_ok=True)
        path = "%s/competition_%d_%d.yaml" % (args.out, trial, stage)
        with open(path, "x") as f:
            f.write("# 自作の配置（公式の部品だけ）。new_stage.py --seed %d --stage %d\ncompetition:\n" % (seed, stage))
            f.writelines("  " + line + "\n" for line in yaml.safe_dump(c, sort_keys=False).splitlines())
        print("%d回目で合格: %s（six.sh には %d_%d を渡す。seed %d）" % (attempt, path, trial, stage, seed))
        check(c, stage)
        return
    sys.exit("40回引いても合格しない（seed %d、ステージ%d）" % (seed, stage))


if __name__ == "__main__":
    main()
