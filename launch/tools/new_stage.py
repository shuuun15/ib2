#!/usr/bin/env python3
"""RoboCup@Space の配置（competition_<試行>_<ステージ>.yaml）を、公式の部品と未知の物体（unknown.yaml）で作り、飛ばせる配置かを確かめる。

作る:   new_stage.py --out <フォルダ> [--count N] [--target any|unknown|known] [--stage 1|2|3] [--trial N] [--seed N]
確かめる: new_stage.py --check <yaml> [<yaml> …]
合格した配置だけを書き出し、未知の物体を重ねた rules.yaml も同じフォルダに置く。不合格があれば終了コード 1。
--check は、配置と同じフォルダの rules.yaml（飛行で使われるもの）で確かめる。なければ unknown.yaml を重ねた定義を使う。
"""
import argparse
import collections
import copy
import glob
import itertools
import os
import random
import re
import sys

import numpy as np
import trimesh
import yaml
from scipy.spatial import cKDTree

RUN = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.expanduser(os.environ.get("RCJP_REPO", "~/int-ball2_simulator/rcjp_space_2026"))
CODE = os.path.expanduser(os.environ.get("RCJP_CODE", RUN + "/data/code/src"))      # ib2 make がイメージから取り出したもの
WORK = os.path.expanduser(os.environ.get("RCJP_WORK", RUN))
UNKNOWN_MODELS = os.path.expanduser(os.environ.get("RCJP_UNKNOWN_MODELS", RUN + "/models"))
MODELS = REPO + "/score_manager/models/"
CONFIG = REPO + "/score_manager/config/"
SHIP = np.array([10.9358938, -2.3364698, 4.8505872])     # 船内モデル jpm.dae を置く位置（iss.urdf）
REACH = 0.94                                             # 競技プログラムが撮影を報告する距離 [m]（採点は 1.0）
KEEP = 0.15                                              # 撮影位置を、物と人の表面から離す距離 [m]

sys.path.insert(0, CODE)
from rcjp_mission.spots import Room  # noqa: E402  競技プログラムと同じ撮影位置の候補を使う

ADDED = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "unknown.yaml")))
for _name, _c in list(ADDED["portable_objects"].items()):      # 3Dモデルを置いていない物は使わない。形が出ず、撮影できないため
    if not os.path.isfile(os.path.join(UNKNOWN_MODELS, _c["model_folder"])):
        print("3Dモデルがないので使わない: " + _name, file=sys.stderr)
        del ADDED["portable_objects"][_name]
        ADDED["unknown"].remove(_name)
UNKNOWN = ADDED["unknown"]
OFFICIAL = [yaml.safe_load(open(CONFIG + "competition_%d_%d.yaml" % (t, s)))["competition"] for t in (1, 2) for s in (1, 2, 3)]
CACHE = {}


def official():
    return yaml.safe_load(open(CONFIG + "rules.yaml"))


def merged():
    """公式の rules.yaml に、未知の物体を重ねたもの"""
    rules = official()
    objects = rules["rules"]["search_points"]["portable_objects"]
    for name, c in ADDED["portable_objects"].items():
        if name not in objects["name"]:
            objects["name"].append(name)
            objects[name] = c
    return rules


def use(rules):
    """以後の検証で使う rules.yaml を決める。船内の形のほかは、位置が変わるので計算し直す"""
    global RULES, FIXED, PORTABLE, PERSONS
    RULES = rules["rules"]["search_points"]
    FIXED, PERSONS = RULES["fixed"]["name"], RULES["human_templates"]["name"]
    PORTABLE = [n for n in RULES["portable_objects"]["name"] if n in RULES["portable_objects"]]
    for key in [k for k in CACHE if k != "ship"]:
        del CACHE[key]


def differences(rules):
    """rules が、公式の rules.yaml に unknown.yaml を重ねたものと違う所"""
    rules, now = copy.deepcopy(rules), merged()
    a, b = (r["rules"]["search_points"].pop("portable_objects") for r in (rules, now))
    names = sorted(n for n in {*a, *b} - {"name"} if a.get(n) != b.get(n))
    return names + ["可搬物のほかの項目"] * (rules != now) or ["名前の一覧"] * (a != b)


def find(path):
    """可搬物のモデルのファイル。飛行では未知の物体のモデルを公式のフォルダに上書きするので、そちらを先に探す"""
    for folder in (UNKNOWN_MODELS, MODELS + "portable_objects/meshes"):
        if os.path.isfile(os.path.join(folder, path)):
            return folder + "/"
    sys.exit("モデルがない: %s（探した場所: %s、%s。未知の物体の場所は RCJP_UNKNOWN_MODELS で変えられる）"
             % (path, UNKNOWN_MODELS, MODELS + "portable_objects/meshes"))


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


def model(folder):
    """物の model.sdf に書いてある、大きさの倍率と向き"""
    text = open(folder + "/model.sdf").read()
    scale, pose = (re.search("<%s>(.*?)</%s>" % (k, k), text) for k in ("scale", "pose"))
    pose = [float(v) for v in pose.group(1).split()] if pose else [0] * 6
    before = trimesh.transformations.euler_matrix(*pose[3:])
    before[:3, 3] = pose[:3]
    return [float(v) for v in scale.group(1).split()] if scale else 1, before


def thing(name):
    """可搬物を、初期位置に置いた形"""
    if name not in CACHE:
        c = RULES["portable_objects"][name]
        if name.startswith("astrobee"):
            d, before = find("astrobee_freeflyer/meshes/body.dae") + "astrobee_freeflyer/meshes/", None
            parts = [mesh(d + "body.dae")]
            for f in ("pmc", "pmc_bumper", "pmc_skin_"):
                q = mesh(d + f + ".dae")
                parts.append(q.copy())
                q.apply_transform(trimesh.transformations.euler_matrix(0, 3.14, 3.14))
                parts.append(q)
            m = trimesh.util.concatenate([trimesh.Trimesh(p.vertices, p.faces, process=False) for p in parts])
        else:
            path = c["model_folder"]                      # ctb は、フォルダの名前だけが書いてある
            path = path if "/" in path else "%s/%s.dae" % (path, path)
            folder = find(path)
            m = mesh(folder + path)
            scale, before = model(folder + path.split("/")[0])
            m.apply_scale(scale)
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


def unknown(name):
    """未知の物体か。coke の別名の can のように、モデルが同じ物も含む"""
    objects = RULES["portable_objects"]
    return objects[name]["model_folder"] in [objects[n]["model_folder"] for n in UNKNOWN if n in objects]


def stuck(target):
    """撮影対象にできないほど船内の面に食い込んでいるか。coke は公式でも対象で、撮れているので除く"""
    used = [RULES["portable_objects"][o["portable_object_name"]]["model_folder"] for o in OFFICIAL]
    return crossing(target, thing(target)) > 0 and RULES["portable_objects"][target]["model_folder"] not in used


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


def wrong_names(c):
    """得点が入らなかったり、位置の情報（TF）が混ざったりする名前"""
    bad = []
    for kind in ("fixed", "portable"):
        name, shown = c[kind + "_object_name"], c[kind + "_object_display_name"]
        if shown != name:                                 # 採点は、報告された表示名を内部名と比べる
            bad.append("%s_object_display_name（%r）が %s_object_name（%r）と違うので、撮影に成功しても加点されない" % (kind, shown, kind, name))
    tf = [c[k] for k in ("portable_object_tf", "human_pos_1_tf", "human_pos_2_tf")]
    used = {*FIXED, "body", "iss_body", "dock_body", "base", "dummy_0", "dummy_1"}
    if not all(isinstance(t, str) and t.strip() for t in tf) or len(set(tf)) < 3 or used & set(tf):
        bad.append("TF の名前が空か、互いに同じか、ほかの物の TF と同じ: %s" % tf)
    for pos, who in c["human_assignments"].items():
        if pos not in RULES["human_obstacles"]["name"] or who not in ("", None, *PERSONS):
            bad.append("宇宙飛行士の位置か名前が rules.yaml にない: %s: %r" % (pos, who))
    return bad


def check(c, stage, quick=False):
    """配置 c（competition の辞書）を確かめる。返り値は不合格の理由と、表示する行のリスト。quick なら、不合格と分かった所でやめる"""
    bad, notes = [], []
    target, dummies = c.get("portable_object_name"), c.get("dummy_objects") or []
    if set(c) != set(OFFICIAL[0]):
        return ["項目が公式の配置と違う: %s" % (set(c) ^ set(OFFICIAL[0]))], []
    things = [target, *dummies]
    if c["fixed_object_name"] not in FIXED or any(n not in PORTABLE for n in things):
        return ["rules.yaml にない名前がある: %s %s" % (c["fixed_object_name"], things)], []
    bad = wrong_names(c)
    if bad:
        return bad, []
    if len(dummies) != 2 or len(set(things)) != 3:
        bad.append("ダミーは2個で、対象と重ならないこと: %s" % things)
    people = [(who, pos) for pos, who in c["human_assignments"].items() if who]
    if len(people) != stage - 1:
        bad.append("ステージ%dの宇宙飛行士は%d人（この配置は%d人）" % (stage, stage - 1, len(people)))
    if len({who for who, _ in people}) < len(people):
        notes.append("2人の宇宙飛行士が同じ人（公式の配置では別の人）")
    n = crossing(target, thing(target))
    if stuck(target):
        bad.append("撮影対象 %s が船内の面に食い込んでいる（横切る辺 %d本）" % (target, n))
    elif n:
        notes.append("撮影対象 %s は船内の面に食い込んでいる（%d本。公式の配置でも対象にしている）" % (target, n))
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
    if quick and bad:
        return bad, []
    count, best = view(target, dummies, people)
    notes.append("撮影位置の候補 %d（%.2f m 以内）、表面が見える割合の最大 %.0f%%" % (count, REACH, 100 * best))
    if not count:
        bad.append("競技プログラムの撮影候補が、%s の %.2f m 以内に1つもない" % (target, REACH))
    elif best < 0.5:
        bad.append("どの撮影位置からも、%s の表面が半分以上見えない" % target)
    first = "対象 %s + %s、ダミー %s、人 %s、未知の物体 %s" % (
        c["fixed_object_name"], target, dummies, people, [n for n in things if unknown(n)] or "なし")
    return bad, ["  " + first] + ["  ・" + line for line in notes]


def least(names, used, rng):
    """使った回数がいちばん少ない名前から1つ引く"""
    low = min(used[n] for n in names)
    return rng.choice([n for n in names if used[n] == low])


def draw(stage, rng, targets, used):
    """配置を1つ引く。撮影対象は targets から選び、未知の物体を必ず1つ以上入れる"""
    fixed, target = least(FIXED, used, rng), least(targets, used, rng)
    dummies = [] if target in UNKNOWN else [rng.choice(UNKNOWN)]
    dummies += rng.sample([n for n in PORTABLE if n not in (target, *dummies)], 2 - len(dummies))
    rng.shuffle(dummies)
    who = {"human_pos_1": "", "human_pos_2": ""}
    who.update(zip(rng.sample(list(who), stage - 1), rng.sample(PERSONS, stage - 1)))     # 2人は別の人にする
    return dict(fixed_object_name=fixed, fixed_object_display_name=fixed, portable_object_name=target,
                portable_object_display_name=target, portable_object_tf=target, human_pos_1_tf="obj_2",
                human_pos_2_tf="obj_3", dummy_objects=dummies, human_assignments=who, time_limit=900)


def check_files(files):
    """配置のファイルを確かめ、不合格の数を返す"""
    failed, last = 0, None
    known = official()["rules"]["search_points"]["portable_objects"]["name"]
    for f in files:
        m = re.fullmatch(r"competition_(\d+)_([123])\.yaml", os.path.basename(f))
        if not m:
            sys.exit("ファイル名は competition_<試行>_<ステージ>.yaml にする: " + f)
        own = os.path.join(os.path.dirname(os.path.abspath(f)), "rules.yaml")
        beside = os.path.isfile(own)
        rules = yaml.safe_load(open(own)) if beside else merged()
        if rules != last:
            use(rules)
            last = rules
            if beside and rules != official() and differences(rules):
                print("%s を使う。unknown.yaml を重ねた定義と違う所: %s" % (own, "、".join(differences(rules))))
        c = yaml.safe_load(open(f))["competition"]
        bad, lines = check(c, int(m.group(2)))
        extra = [n for n in (c.get("portable_object_name"), *(c.get("dummy_objects") or [])) if n in PORTABLE and n not in known]
        if extra and not beside:
            bad.append("%s は公式の rules.yaml にない。このままでは現れないので、重ねた rules.yaml を同じフォルダに置く" % extra)
        print("\n".join([os.path.basename(f), *lines, *("  NG " + x for x in bad), "  => " + ("不合格" if bad else "合格")]))
        failed += bool(bad)
    return failed


def write_rules(folder, rules):
    """重ねた rules.yaml を書く。同じ内容があれば書かない"""
    path = folder + "/rules.yaml"
    if os.path.exists(path):
        if yaml.safe_load(open(path)) != rules:
            sys.exit("%s の内容が、今の定義と違う（%s）。上書きしない。別のフォルダに出すか、要らなければ消してからやり直す"
                     % (path, "、".join(differences(yaml.safe_load(open(path))))))
        return
    os.makedirs(folder, exist_ok=True)
    with open(path, "x") as f:
        f.write("# 公式の rules.yaml に、unknown.yaml の未知の物体を重ねたもの（new_stage.py が書いた）\n")
        yaml.safe_dump(rules, f, sort_keys=False, allow_unicode=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--check", nargs="+", metavar="YAML")
    ap.add_argument("--out", metavar="DIR")
    ap.add_argument("--count", type=int, default=1, help="作る数")
    ap.add_argument("--target", choices=("any", "unknown", "known"), default="any",
                    help="撮影対象の種類。any は、未知の物体と学習済みの物を半分ずつにする")
    ap.add_argument("--stage", type=int, choices=(1, 2, 3))
    ap.add_argument("--trial", type=int)
    ap.add_argument("--seed", type=int)
    args = ap.parse_args()
    if args.check:
        sys.exit(1 if check_files(args.check) else 0)
    if not args.out:
        ap.error("--out か --check が要る")
    if args.count < 1 or args.trial and args.count > 1:
        ap.error("--count は1以上。--trial を付けるときは1")
    if args.trial is not None and args.trial < 3:
        ap.error("試行 1、2 は公式の配置。3以上にする")
    seed = args.seed if args.seed is not None else random.SystemRandom().randrange(10 ** 6)
    rng, rules = random.Random(seed), merged()
    use(rules)
    write_rules(args.out, rules)
    old = [yaml.safe_load(open(f))["competition"] for f in glob.glob(glob.escape(args.out) + "/competition_*.yaml")]
    used = collections.Counter(c[k] for c in old for k in ("fixed_object_name", "portable_object_name"))
    kinds = {"unknown": [n for n in UNKNOWN if not stuck(n)], "known": [n for n in PORTABLE if n not in UNKNOWN and not stuck(n)]}
    same = [(o["fixed_object_name"], o["portable_object_name"], o["human_assignments"]) for o in OFFICIAL]
    stages, made = [], []
    for _ in range(args.count):
        stages = stages or rng.sample((1, 2, 3), 3)           # 指定がなければ、3つのステージを順に回す
        stage = args.stage or stages.pop()
        trial = args.trial or next(t for t in itertools.count(3)
                                   if not os.path.exists("%s/competition_%d_%d.yaml" % (args.out, t, stage)))
        path = "%s/competition_%d_%d.yaml" % (args.out, trial, stage)
        if os.path.exists(path):
            sys.exit("もうある: " + path)
        total = {k: sum(used[n] for n in names) for k, names in kinds.items()}
        kind = args.target if args.target != "any" else least(list(kinds), total, rng)       # 少ないほうの種類にして、半分ずつに近づける
        fails = collections.Counter()
        for attempt in range(1, 41):
            c = draw(stage, rng, [n for n in kinds[kind] if fails[n] < 5] or kinds[kind], used)     # 5回だめなら、ほかの対象にする
            if c in old or (c["fixed_object_name"], c["portable_object_name"], c["human_assignments"]) in same:
                continue
            bad, lines = check(c, stage, quick=True)
            if not bad:
                break
            fails[c["portable_object_name"]] += 1
        else:
            sys.exit("40回引いても合格しない（seed %d、ステージ%d）。書き出した配置: %s" % (seed, stage, " ".join(made) or "なし"))
        with open(path, "x") as f:
            f.write("# 自作の配置（公式の部品と未知の物体）。new_stage.py --seed %d --target %s の%d個目\ncompetition:\n"
                    % (seed, args.target, len(made) + 1))
            f.writelines("  " + line + "\n" for line in yaml.safe_dump(c, sort_keys=False).splitlines())
        old.append(c)
        used.update((c["fixed_object_name"], c["portable_object_name"]))
        made.append("%d_%d" % (trial, stage))
        print("\n".join(["%d回目で合格: %s（seed %d）" % (attempt, path, seed), *lines]), flush=True)
    print("作った設定: " + " ".join(made))


if __name__ == "__main__":
    main()
