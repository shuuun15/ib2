#!/usr/bin/env python3
"""1回の飛行の記録（runs/<回> フォルダ）の要約を出す。使い方: python3 -I result.py <runs/…> […]"""
import glob
import json
import math
import os
import re
import sys


def lines(path):
    try:
        return open(path, errors="replace").read().splitlines()
    except OSError:
        return []


def jsonl(path):
    out = []
    for line in lines(path):
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


for run in sys.argv[1:]:
    print("== " + os.path.basename(os.path.abspath(run)))
    score = "\n".join(lines(run + "/score.yaml"))
    last = score[score.rfind("- timestamp"):] if "- timestamp" in score else ""
    print(" ".join(last.replace("- ", "").split()) or "NG 得点の記録がない")
    truth = jsonl(run + "/truth.jsonl")
    log = [x for f in glob.glob(run + "/rcjp_log/*.jsonl") for x in jsonl(f)]
    config = next((x["competition"] for x in truth if x.get("kind") == "config"), {})
    print("配置: %s + %s ダミー %s 人 %s" % tuple(config.get(k) for k in
          ("fixed_object_name", "portable_object_name", "dummy_objects", "human_assignments")))
    contacts = [x for x in truth if x.get("kind") == "contact"]
    print("接触: %d %s" % (len(contacts), [(round(x["clock"], 1), x["other"]) for x in contacts[:5]]))
    for x in log:
        if x.get("kind") == "shot":
            print("撮影 %-10s 報告成功 %d / %d回  違う箱 %s  %.1f秒  %.2f m %.0f度" % (
                x["target"], x["reported"], x["tried"], x["wrong"], x["seconds"], x["distance"], x["angle"]))
        elif x.get("kind") in ("look around", "search", "reroute"):
            print("途中の動き: %s %s" % (x["kind"], x.get("count", x.get("target", ""))))
    body = [x for x in truth if "body" in x]
    seen = [x for x in log if x.get("kind") == "outbound" and x.get("people")]
    if body and seen:
        real = min(body, key=lambda x: abs(x["clock"] - seen[-1]["clock"]))
        humans = [real[k][:3] for k in real if k.startswith("human")]
        if humans:
            print("宇宙飛行士の見積もりのずれ [m]（行きの終わり）:",
                  [round(min(math.dist(p, h) for p in seen[-1]["people"]), 2) for h in humans])
    bad = [re.sub(r"\x1b\[[0-9;]*m", "", t)[:160] for t in lines(run + "/user.log")
           if re.search(r"Traceback|画像を調べられない|\[mission\] (failed|stopped)", t)]
    print("ログの異常: %d %s" % (len(bad), bad[:3]))
    warned = {}
    for t in lines(run + "/user.log"):
        if re.search(r"\[WARN\]|\[ERROR\]|^Warning:", t):
            t = re.sub(r"\x1b\[[0-9;]*m|\[(WARN|ERROR)\] \[[^]]*\]: ", "", t)
            kind = re.sub(r"[0-9]+(\.[0-9]+)?", "N", t)[:60]                  # 数字だけが違うものは同じ種類として数える
            warned.setdefault(kind, [0, t[:120]])[0] += 1
    print("警告: %d件" % sum(n for n, _ in warned.values()))
    for n, t in sorted(warned.values(), reverse=True)[:5]:
        print("  %d件 %s" % (n, t))
