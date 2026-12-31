# 答え合わせ用: 機体・宇宙飛行士・可搬物の本当の位置（iss_body）、機体の接触、得点の変化を記録する（調査用）。本体のプログラムはこれを使わない
# シミュレータのコンテナの中で動かす。使い方: truth.py <出力の JSONL>。毎秒 10 回（実時間）
import json, os, re, subprocess, sys, threading, time
import rospkg, rospy, tf2_ros, yaml
rospy.init_node("truth", anonymous=True); buf = tf2_ros.Buffer(); lis = tf2_ros.TransformListener(buf); out = open(sys.argv[1], "w", buffering=1); g = rospy.get_param
names = {"body": "body"}
for h in ("human_pos_1", "human_pos_2"):
    if g("/competition/human_assignments/" + h, "") not in ("", "null"): names[h] = g("/competition/%s_tf" % h, h)
names["portable"] = g("/competition/portable_object_tf", g("/competition/portable_object_name", ""))
for i, d in enumerate(g("/competition/dummy_objects", None) or []): names["dummy_" + d] = "dummy_%d" % i      # ダミーの TF 名は、物の名前ではなく番号
out.write(json.dumps(dict(kind="config", competition=g("/competition", {}))) + "\n")
def contacts():
    p = subprocess.Popen(["gz", "topic", "-e", "/gazebo/default/physics/contacts"], stdout=subprocess.PIPE, text=True); a = None; last = {}
    for line in p.stdout:
        m = re.search(r'collision([12]):\s+"([^"]+)"', line)
        if not m: continue
        if m.group(1) == "1": a = m.group(2); continue
        b = m.group(2)
        if a and (a.startswith("ib2") or b.startswith("ib2")):
            o = b if a.startswith("ib2") else a
            if time.time() - last.get(o, 0) > .5: last[o] = time.time(); out.write(json.dumps(dict(kind="contact", clock=rospy.get_time(), other=o)) + "\n"); print("接触: %.1f 秒 %s" % (rospy.get_time(), o), flush=True)
threading.Thread(target=contacts, daemon=True).start()
scores = "%s/scores/%s/score.yaml" % (rospkg.RosPack().get_path("score_manager"), g("/competition/team_name", ""))
def changed():      # 採点プログラムは、加点のたびにこのファイルを置き換える
    try: return os.stat(scores).st_mtime_ns
    except OSError: return None
written = changed()
while not rospy.is_shutdown():
    if changed() != written:
        written = changed()
        try: out.write(json.dumps(dict(yaml.safe_load(open(scores))["trials"][-1], kind="score", clock=round(rospy.get_time(), 3)), default=str) + "\n")
        except Exception as e: print("得点を読めない: %r" % e, flush=True)
    r = dict(kind="truth", clock=round(rospy.get_time(), 3), wall=round(time.time(), 2))
    for n, f in names.items():
        try: t = buf.lookup_transform("iss_body", f, rospy.Time(0)).transform
        except Exception: continue
        r[n] = [round(float(v), 4) for v in (t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)]
    out.write(json.dumps(r) + "\n"); time.sleep(.1)
