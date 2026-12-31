#!/usr/bin/env python3
"""監視画面と写真の保存を、シミュレータを使わずに確かめる。使い方: python3 tools/test_monitor.py"""
import base64
import glob
import html
import http.client
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def get(port, path):
    link = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    link.request("GET", path)
    answer = link.getresponse()
    return answer.status, answer.read()


class FrontWeb(unittest.TestCase):
    """正面カメラの画像を出す所"""

    def setUp(self):
        import front_web
        self.live = front_web.Live()
        shots = [(10.0, b"ten"), (10.3, b"ten-three"), (10.6, b"ten-six")]
        self.server = front_web.serve(0, self.live, lambda clock: front_web.nearest(shots, clock), lambda: {"clock": 10.6, "found": ["ctb No.1456"]})
        self.port = self.server.server_address[1]
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def test_photo_is_the_nearest_image(self):
        self.assertEqual(get(self.port, "/at?clock=10.4"), (200, b"ten-three"))

    def test_no_photo_when_every_image_is_far(self):
        self.assertEqual(get(self.port, "/at?clock=11.7")[0], 404)

    def test_no_photo_without_a_clock(self):
        self.assertEqual(get(self.port, "/at")[0], 404)
        self.assertEqual(get(self.port, "/at?clock=x")[0], 404)

    def test_waits_for_the_image_after_the_clock(self):
        import front_web
        shots = [(10.0, "before")]
        threading.Timer(0.2, lambda: shots.append((10.5, "after"))).start()
        self.assertEqual(front_web.pick(lambda: shots, 10.4), "after")

    def test_does_not_wait_forever(self):
        import front_web
        self.assertEqual(front_web.pick(lambda: [(10.0, "before")], 10.4, limit=0.2), "before")

    def test_keeps_images_by_time_not_by_number(self):
        import front_web
        recent = front_web.Recent(hold=10.0)
        for i in range(300):                     # 1秒に 20 枚ずつ、15 秒分
            recent.put(i * 0.05, 100 + i * 0.05, i)
        clocks = [clock for clock, _ in recent.images()]
        self.assertAlmostEqual(clocks[0], 104.95, delta=0.06)      # 10 秒前まで残り、それより前は残さない
        self.assertAlmostEqual(clocks[-1], 114.95)

    def test_status(self):
        code, body = get(self.port, "/status")
        self.assertEqual((code, json.loads(body)["found"]), (200, ["ctb No.1456"]))

    def test_live_sends_each_new_image_with_its_end(self):
        self.live.put(b"first")
        link = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        link.request("GET", "/live")
        answer = link.getresponse()
        self.assertIn("multipart/x-mixed-replace", answer.getheader("Content-Type"))

        def part():
            """1枚分。次の画像を待たずに、区切りまで届くこと（届かないと、Chrome は1枚遅れて映す）"""
            text = b""
            while not text.endswith(b"--frame\r\n") or b"\r\n\r\n" not in text:
                text += answer.read(1)
            return text.split(b"\r\n\r\n", 1)[1].split(b"\r\n--frame")[0]
        self.assertEqual(part(), b"first")
        self.live.put(b"second")
        self.assertEqual(part(), b"second")
        link.close()


LOG = "[INFO] [1798664267.6, %.3f]: %s\n"
CONFIG = {"kind": "config", "competition": {"fixed_object_display_name": "airlock", "portable_object_display_name": "ctb_1023", "dummy_objects": ["tape"],
          "human_assignments": {"human_pos_1": "", "human_pos_2": "person_g"}, "time_limit": 900, "stage": 2, "trial_number": 3}}
FAKE_DOCKER = r"""#!/bin/bash
# run_mission.sh が呼ぶ docker の代わり。$T/user.log と $T/box.jsonl が、飛んでいるコンテナの中身
say() { echo "[INFO] [1798664267.6, $1]: $2" >>"$T/user.log"; }
row() { echo "{\"kind\": \"$2\", \"clock\": $1, $3}" >>"$T/box.jsonl"; }
fly() {
  say 12.0 "記録: /root/.ros/rcjp_log/box.jsonl"; row 23.7 targets '"fixed": "airlock"'; sleep 1
  row 63.371 shot '"target": "airlock", "reported": 2'; sleep 2.5
  row 72.824 shot '"target": "ctb 1023/b", "reported": 0'; sleep "${MORE:-1.5}"; say 112.9 "[mission] complete"
}
case "$1 $*" in
  logs*" -f "*) exec tail -n +1 -f "$T/user.log" ;;
  logs*) cat "$T/user.log" 2>/dev/null ;;
  exec*"tail -n +1 -f"*) exec tail -n +1 -f "$T/box.jsonl" ;;
  exec*"python3 -u /tmp/truth.py"*) echo '{"kind": "config"}'; echo "接触: 1.0 秒 壁" >&2; while [ ! -e "$T/landed" ]; do sleep 0.1; done; echo '{"kind": "truth"}' ;;
  exec*"pkill -INT -f truth.py"*) touch "$T/landed" ;;
  exec*user_logic*) fly >/dev/null 2>&1 & ;;
  exec*"command: 1, user:"*) say 11.2 "[mission] ready" ;;
  exec*team_name*) echo "'test'" ;;
  cp*"rcjp_log "*) mkdir -p "${@: -1}/rcjp_log"; cp "$T/box.jsonl" "${@: -1}/rcjp_log/box.jsonl" ;;
  cp*score.yaml*) echo "- stage: 1" >"${@: -1}" ;;
esac
exit 0
"""


def wait(what, limit=15.0):
    end = time.time() + limit
    while time.time() < end:
        if what():
            return True
        time.sleep(0.05)
    return False


class RunMission(unittest.TestCase):
    """飛行の道具。偽の docker と curl で動かす"""

    def setUp(self):
        self.top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.top, True)
        os.makedirs(self.top + "/run/tools")
        os.makedirs(self.top + "/bin")
        for name in ("run_mission.sh", "truth.py"):
            shutil.copy(os.path.join(HERE, name), self.top + "/run/tools/")
        curl = '#!/bin/bash\nwhile [ $# -gt 1 ]; do [ "$1" = -o ] && f=$2; shift; done\necho "$1" >"$f"\n'
        for name, text in (("docker", FAKE_DOCKER), ("curl", curl)):
            with open(self.top + "/bin/" + name, "w") as f:
                f.write(text)
            os.chmod(self.top + "/bin/" + name, 0o755)

    def fly(self, **env):
        env = dict(os.environ, T=self.top, PATH=self.top + "/bin:" + os.environ["PATH"], **env)
        p = subprocess.Popen(["bash", self.top + "/run/tools/run_mission.sh", "t3_s1"], env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
                             preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))      # 裏で試験すると、Ctrl+C を無視する設定が伝わるため
        self.addCleanup(p.stdout.close)
        self.assertTrue(wait(lambda: glob.glob(self.top + "/run/results/*_t3_s1")))
        return p, glob.glob(self.top + "/run/results/*_t3_s1")[0]

    def left(self):
        """偽の docker が残していないか"""
        return subprocess.run(["pgrep", "-af", self.top], stdout=subprocess.PIPE, text=True).stdout

    def test_records_grow_while_flying_and_photos_are_kept(self):
        p, out = self.fly()
        self.assertTrue(wait(lambda: os.path.exists(out + "/photos/01_airlock.jpg")))
        self.assertTrue(os.path.exists("/proc/" + read(out + "/running").strip()))
        self.assertIn("[mission] ready", read(out + "/user.log"))
        self.assertNotIn("complete", read(out + "/user.log"))
        self.assertIn('"shot"', read(out + "/rcjp_log/box.jsonl"))
        self.assertIn('"config"', read(out + "/truth.jsonl"))
        shown = p.communicate(timeout=30)[0].decode()
        self.assertEqual(sorted(os.listdir(out)), ["contacts.txt", "photos", "rcjp_log", "score.yaml", "truth.jsonl", "user.log"])      # running は消える
        self.assertEqual(sorted(os.listdir(out + "/photos")), ["01_airlock.jpg", "02_ctb_1023_b.jpg"])
        self.assertIn("clock=63.371", read(out + "/photos/01_airlock.jpg"))
        self.assertIn("clock=72.824", read(out + "/photos/02_ctb_1023_b.jpg"))
        self.assertIn("[mission] complete", read(out + "/user.log"))
        self.assertEqual(read(out + "/truth.jsonl").count("\n"), 2)
        self.assertEqual(read(out + "/contacts.txt"), "接触: 1.0 秒 壁\n")
        self.assertIn("[mission] complete", shown)
        self.assertEqual(self.left(), "")

    def test_ctrl_c_leaves_nothing_running(self):
        p, out = self.fly(MORE="1")
        self.assertTrue(wait(lambda: os.path.exists(out + "/rcjp_log/box.jsonl")))
        os.killpg(p.pid, signal.SIGINT)
        p.communicate(timeout=10)
        self.assertFalse(os.path.exists(out + "/running"))
        self.assertTrue(wait(lambda: "tail" not in self.left() and "truth.py" not in self.left(), 5), self.left())


FAKE_ROS = {
    "rospy.py": """
import os, time
class Time:
    def __init__(self, *_): pass
class Service: pass
_n = [0]
def init_node(*_, **__): pass
def get_time(): return 40.0 + _n[0]
def is_shutdown():
    _n[0] += 1
    if _n[0] == 3:
        with open(os.environ["T"] + "/score_manager/scores/test/score.yaml", "w") as f: f.write("trials:\\n- timestamp: '2026-12-31 05:57:47'\\n  start_task: 10\\n  elapsed_time: 00:00:00\\n  final_score: 10\\n")
    return _n[0] > 6
def get_param(name, default=None):
    c = {"dummy_objects": ["tape"], "human_assignments": {"human_pos_1": "", "human_pos_2": "person_g"}, "portable_object_tf": "ctb_1023", "team_name": "test"}
    if name == "/competition": return c
    x = c
    for k in name.split("/")[2:]:
        if k not in x: return default
        x = x[k]
    return x
""",
    "tf2_ros.py": """
from types import SimpleNamespace as N
class Buffer:
    def lookup_transform(self, base, frame, when):
        if frame == "dummy_0": raise KeyError(frame)
        return N(transform=N(translation=N(x=1, y=2, z=3), rotation=N(x=0, y=0, z=0, w=1)))
class TransformListener:
    def __init__(self, buf): pass
""",
    "rospkg.py": """
import os
class RosPack:
    def get_path(self, name): return os.environ["T"] + "/" + name
""",
}


class Truth(unittest.TestCase):
    """答え合わせ用の記録。ROS は偽物を使う"""

    def test_rows(self):
        top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, top, True)
        os.makedirs(top + "/score_manager/scores/test")
        with open(top + "/score_manager/scores/test/score.yaml", "w") as f:
            f.write("trials:\n- final_score: 77\n")         # 前の回の得点は、今回のものとして出さない
        for name, text in FAKE_ROS.items():
            with open(top + "/" + name, "w") as f:
                f.write(text)
        with open(top + "/gz", "w") as f:
            f.write('#!/bin/bash\nprintf \'  collision1: "ib2::body"\\n  collision2: "laptop::link_0"\\n\'\n')
        os.chmod(top + "/gz", 0o755)
        env = dict(os.environ, T=top, PYTHONPATH=top, PATH=top + ":" + os.environ["PATH"])
        done = subprocess.run([sys.executable, "-u", os.path.join(HERE, "truth.py"), "/dev/stdout"], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=20)
        rows = [json.loads(line) for line in done.stdout.decode().splitlines() if line.startswith("{")]
        self.assertEqual(rows[0]["kind"], "config")
        self.assertIn("laptop::link_0", [r.get("other") for r in rows])
        pose = next(r for r in rows if r["kind"] == "truth")
        self.assertEqual(sorted(set(pose) - {"kind", "clock", "wall"}), ["body", "human_pos_2", "portable"])
        scores = [r for r in rows if r["kind"] == "score"]
        self.assertEqual([(r["final_score"], r["start_task"]) for r in scores], [(10, 10)], done.stderr.decode()[-300:])


def row(kind, clock, **more):
    return json.dumps(dict(kind=kind, clock=clock, **more), ensure_ascii=False) + "\n"


def step(kind, clock, **more):
    """行きと帰りの判断の記録。0.6 秒に1行"""
    return row(kind, clock, **dict(dict(p=[10.93, -5.0, 4.2], lane=[10.93, 4.2], waiting=False, stuck=0.0, thing=9.0), **more))


def shot(clock, target, **more):
    return row("shot", clock, **dict(dict(target=target, reported=2, tried=2, wrong=False, number=0.0, distance=0.92, angle=4.0), **more))


PLACE, SPOT = [10.0, -9.0, 4.3], [10.77, -8.54, 4.5]
GOOD = [row("targets", 17.8, fixed="equipment", portable="ctb_1456", place=PLACE), step("outbound", 17.9, thing=0.36), step("outbound", 41.0),
        row("ready", 41.6, goal=SPOT), row("plan", 41.7, target="equipment", p=SPOT), shot(52.8, "equipment"), row("plan", 52.8, target="ctb_1456", p=SPOT),
        shot(61.8, "ctb_1456", distance=0.91, angle=17.2), row("home", 61.9, end=SPOT), step("return", 62.0, lane=[10.3, 4.8], thing=0.3564), step("return", 101.0),
        row("docked", 108.6)]
GOOD_LOG = [LOG % (12.0, "[mission] navigation on"), LOG % (17.8, "[mission] competition_start: Go to the inspection area, take pictures of equipment and ctb_1456."),
            LOG % (41.6, "[mission] outbound: arrived (24 s)"), LOG % (61.9, "[mission] photos: 2/2"), LOG % (101.9, "[mission] docking"), LOG % (109.5, "[mission] complete")]


class Story(unittest.TestCase):
    """results/<回> の記録から、画面に出す項目を作る所"""

    def setUp(self):
        import flight
        self.top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.top, True)
        os.makedirs(self.top + "/rcjp_log")
        self.flight, self.items = flight.Flight(self.top), []

    def add(self, name, *lines):
        with open(os.path.join(self.top, name), "a") as f:
            f.write("".join(lines))

    def journal(self, *lines):
        self.add("rcjp_log/20261231_000000.jsonl", *lines)
        return self.read()

    def read(self):
        new = self.flight.read()
        self.items += new
        return new

    def of(self, kind, *keys):
        got = [tuple(i.get(k) for k in keys) for i in sorted((i for i in self.items if i["k"] == kind), key=lambda i: i["c"])]
        return [g[0] for g in got] if len(keys) == 1 else got

    def test_phases_and_words_of_a_good_flight(self):
        self.add("user.log", *GOOD_LOG)
        self.journal(*GOOD)
        self.assertEqual(self.of("phase", "big", "name"), [("準備", "準備"), ("行き", "点検エリアへ"), ("撮影", "equipment を撮る"), ("撮影", "ctb_1456 を撮る"), ("帰り", "帰る"), ("ドッキング", "ドッキング")])
        self.assertEqual(self.of("say", "text"), ["指示：equipment と ctb_1456 を撮る", "ctb_1456 を見つけた", "点検エリアに着いた", "equipment の撮影位置を決めた", "equipment を撮った",
                                                  "ctb_1456 の撮影位置を決めた", "ctb_1456 を撮った", "帰り始めた", "ドッキングを始めた", "ドックに収まった", "完了した"])
        self.assertEqual(self.of("start", "c", "place"), [(17.8, PLACE)])
        self.assertEqual(self.of("end", "c", "big"), [(109.5, "完了")])

    def test_what_it_is_doing_now(self):
        self.journal(*GOOD)
        now = {i["c"]: (i["text"], i.get("sub"), i.get("to")) for i in self.items if i["k"] == "now"}
        self.assertEqual(now[17.9], ("点検エリアへ向かっている", "いちばん近い物まで 0.36 m", None))
        self.assertEqual(now[41.0], ("点検エリアへ向かっている", "近くに物はない", None))
        self.assertEqual(now[41.7], ("equipment の撮影位置へ向かっている", None, SPOT))
        self.assertEqual(now[62.0], ("帰りの通路へ移っている", "いちばん近い物まで 0.36 m", None))
        self.assertEqual(now[101.0][0], "ドックへ向かっている")

    def test_photos(self):
        self.journal(*GOOD)
        self.assertEqual(self.of("shot", "n", "target", "reported", "tried", "distance", "angle"), [(1, "equipment", 2, 2, 0.92, 4.0), (2, "ctb_1456", 2, 2, 0.91, 17.2)])

    def test_reads_only_what_is_new(self):
        whole = "".join(GOOD)
        self.journal(whole[:700])                    # 行の途中まで届いた
        self.journal(whole[700:])
        self.assertEqual(self.of("shot", "n"), [1, 2])
        self.assertEqual(self.read(), [])
        path = self.top + "/rcjp_log/20261231_000000.jsonl"      # 飛行のあと、同じ中身のファイルで置き換わる
        os.remove(path)
        self.assertEqual(self.read(), [])
        self.journal(*GOOD)
        self.assertEqual(self.of("shot", "n"), [1, 2])

    def test_lines_it_cannot_read_are_skipped(self):
        self.journal("こわれた行\n", '{"kind": "shot"}\n', "[1, 2]\n", *GOOD)
        self.assertEqual(self.of("shot", "n"), [1, 2])

    def test_going_home_to_look_again_is_not_the_return(self):
        self.journal(*GOOD[:6], *[row("look around", 53.0 + n, count=n + 1) for n in range(4)], row("home", 57.0, end=SPOT), row("look around", 60.0, count=5),
                     row("plan", 62.0, target="ctb_1456", p=SPOT), shot(66.0, "ctb_1456"), row("home", 66.1, end=SPOT))
        self.assertEqual(self.of("phase", "c", "name")[-2:], [(53.0, "ctb_1456 を撮る"), (66.1, "帰る")])
        self.assertIn((57.0, "帰りの出発点へ移って、もう1周見回す"), self.of("say", "c", "text"))
        self.assertIn((53.0, "ctb_1456 を探して、その場で見回す（1回目）"), self.of("say", "c", "text"))

    def test_return_without_the_second_photo(self):
        self.journal(*GOOD[:6], row("look around", 53.0, count=1), row("home", 300.0, end=SPOT), step("return", 301.0), step("return", 302.0))
        self.assertEqual(self.of("phase", "c", "name")[-1], (300.0, "帰る"))
        self.assertEqual(self.of("say", "text")[-1], "帰り始めた")

    def test_object_it_has_not_learned(self):
        self.journal(row("targets", 17.8, fixed="airlock", portable="camera", place=PLACE), shot(50.0, "airlock"), row("switch", 50.5, target="camera", looks=0),
                     row("floats", 51.0, found=[{"p": SPOT}, {"p": SPOT}]), row("sweep", 60.0, p=SPOT), row("sweep", 62.0, p=SPOT), shot(63.0, "camera", distance=0.0, angle=0.0), row("home", 63.1, end=SPOT))
        self.assertEqual(self.of("phase", "name")[-1], "帰る")
        words = self.of("say", "text")
        self.assertIn("camera を、学習していない物とみなして探す", words)
        self.assertIn("浮いている物を2つ見つけた。確かな順に撮ってみる", words)
        self.assertEqual(sum("部屋を回りながら" in w for w in words), 1)
        self.assertEqual(self.of("shot", "distance", "angle")[-1], (None, None))      # 測っていない

    def test_giving_up_an_unknown_object_is_the_return(self):
        self.journal(row("targets", 17.8, fixed="airlock", portable="camera", place=PLACE), *[row("look around", 50.0 + n, count=n + 1) for n in range(4)], row("sweep", 60.0, p=SPOT), row("home", 90.0, end=SPOT))
        self.assertEqual(self.of("phase", "c", "name")[-1], (90.0, "帰る"))

    def test_photos_that_failed(self):
        self.journal(*GOOD[:5], shot(52.8, "equipment", reported=0, tried=5), shot(70.0, "ctb_1456", reported=0, wrong=True, number=4678.0))
        self.assertIn(("equipment を撮れなかった", "warn"), self.of("say", "text", "mark"))
        self.assertIn(("ctb_1456 ではない箱だった", "warn"), self.of("say", "text", "mark"))

    def test_checking_before_it_goes(self):
        """確かでない箱へ向かう前に2眼で見たことと、報告が続けて失敗して近づいたこと"""
        for turned, seen, word in ((True, True, "見つかった"), (False, True, "見回して見つかった"), (False, False, "見つからない")):
            with self.subTest(word=word):
                self.setUp()
                self.journal(*GOOD[:6], row("confirm", 60.0, p=SPOT, turned=turned, seen=seen, first=None, seconds=10.4), row("plan", 60.1, target="ctb_1456", p=SPOT), row("nearer", 61.0, target="ctb_1456", tried=5))
                self.assertEqual(self.of("say", "text")[-3:], ["ctb_1456 を2眼で確かめた（%s）" % word, "ctb_1456 の撮影位置を決めた", "ctb_1456 の報告が続けて失敗したので、近づく"])
                self.assertEqual(self.of("phase", "c", "name")[-1], (60.0, "ctb_1456 を撮る"))

    def test_waiting_and_stuck(self):
        self.journal(GOOD[0], step("outbound", 18, waiting=True), step("outbound", 19, waiting=True), step("outbound", 20), step("outbound", 24, stuck=4.0), step("outbound", 25, stuck=5.0))
        self.assertEqual(self.of("say", "text")[1:], ["道が空くのを待つ", "進めないので、道を探し直す"])
        self.assertEqual(self.of("now", "text", "sub")[-1], ("進めないので、道を探し直している", "5 秒進んでいない"))

    def test_new_way_and_search(self):
        self.journal(*GOOD[:5], row("search", 45.0, target="equipment", count=0), row("search", 46.0, target="equipment", count=1), row("reroute", 47.0, target="equipment", p=SPOT),
                     row("plan", 48.0, target="equipment", p=SPOT))
        self.assertEqual(self.of("say", "text")[-3:], ["equipment が正面カメラに写らないので、見回す", "道がふさがってきたので、equipment の撮影位置を選び直した", "equipment の撮影位置を決め直した"])

    def test_failure_and_warnings(self):
        self.add("user.log", LOG % (30.0, "[mission] outbound: time out (300 s)"), "[WARN] [1798664267.6, 31.0]: 目標から 0.31 m ずれた（1 回目）。今の位置から飛び直す\n",
                 "\x1b[31m[ERROR] [1798664267.6, 32.0]: 中止: ドックの前で構えられない\x1b[0m\n", LOG % (32.0, "[mission] failed: ドックの前で構えられない"))
        self.read()
        self.assertEqual(self.of("say", "text", "mark"), [("時間切れで行きを終えた", "warn"), ("目標から 0.31 m ずれた（1 回目）。今の位置から飛び直す", "warn"), ("中止: ドックの前で構えられない", "bad")])
        self.assertEqual(self.of("end", "big", "text"), [("失敗", "ドックの前で構えられない")])

    def test_program_died(self):
        self.add("user.log", LOG % (30.0, "[mission] outbound"), "[rcjp_mission-1] process has died [pid 62, exit code 1, cmd ...].\n")
        self.read()
        self.assertEqual(self.of("end", "c", "big", "text"), [(30.0, "失敗", "競技プログラムが落ちた")])

    def test_photos_were_too_few(self):
        self.add("user.log", LOG % (90.0, "[mission] photos: 1/2"))
        self.read()
        self.assertEqual(self.of("say", "text", "mark"), [("撮れたのは 1/2", "warn")])

    def test_start_was_refused(self):
        self.add("user.log", LOG % (17.0, "[mission] competition_start: Robot is not in docking area."))
        self.read()
        self.assertEqual(self.of("say", "text"), ["競技を始められない：Robot is not in docking area."])

    def test_start_from_the_log_alone(self):
        """判断の記録は、ログより少し遅れて届く。届いたあとに、同じ段階を二重に出さない"""
        self.add("user.log", *GOOD_LOG[:2])
        self.read()
        self.assertEqual((self.of("start", "c", "place"), self.of("phase", "name")), ([(17.8, None)], ["準備", "点検エリアへ"]))
        self.assertEqual(self.of("say", "text"), ["指示：equipment と ctb_1456 を撮る"])
        self.journal(*GOOD[:2])
        self.assertEqual((self.of("start", "place"), self.of("phase", "name")), ([None, PLACE], ["準備", "点検エリアへ"]))
        self.assertEqual(self.of("say", "text"), ["指示：equipment と ctb_1456 を撮る"])

    def test_poses(self):
        body = [10.9, -3.6, 4.1, 0, 0, 0.7071, 0.7071]            # 上を軸に 90 度回っている。カメラ（+x）は +y を向く
        self.add("truth.jsonl", json.dumps(CONFIG) + "\n", row("truth", 5.0, wall=100.0), row("truth", 5.1, wall=100.1, body=body, portable=[1, 2, 3, 0, 0, 0, 1], dummy_tape=[4, 5, 6, 0, 0, 0, 1], human_pos_2=[7, 8, 9, 0, 0, 0, 1]),
                 row("truth", 5.2, wall=100.2, body=body), row("truth", 5.35, wall=100.4, body=body), row("truth", 5.35, wall=104.4, body=body))
        self.read()
        self.assertEqual(self.of("pose", "c"), [5.1, 5.35])       # 0.2 秒より細かい分は間引く
        first = next(i for i in self.items if i["k"] == "pose")
        self.assertEqual((first["p"], first["things"], first["humans"]), ([10.9, -3.6, 4.1], {"ctb_1023": [1, 2, 3], "tape": [4, 5, 6]}, [[7, 8, 9]]))
        self.assertAlmostEqual(first["f"][1], 1.0, 3)
        config = next(i for i in self.items if i["k"] == "config")
        self.assertEqual((config["humans"], config["limit"], config["trial"], config["stage"], config["full"]), (1, 900, 3, 2, 180))
        self.assertEqual((self.flight.wall, round(self.flight.wall - self.flight.moved, 1)), (104.4, 4.0))      # 時計が4秒止まっている

    def test_score(self):
        self.add("truth.jsonl", json.dumps(CONFIG) + "\n", row("score", 30.0, final_score=10, start_task=10, elapsed_time="00:00:00"),
                 row("score", 103.0, final_score=179, start_task=10, navigation_outbound=20, obstacle_avoidance_outbound=10, safety_bonus_outbound=20, search_task=40, navigation_return=20,
                     obstacle_avoidance_return=10, safety_bonus_return=20, docking_task=20, time_bonus=9, elapsed_time="00:01:25"))
        self.add("score.yaml", "trials:\n- final_score: 179\n")
        self.read()
        self.assertEqual(self.of("score", "c", "total", "elapsed"), [(30.0, 10, None), (103.0, 179, 85)])
        self.assertEqual(self.of("score", "parts")[-1], [["出発", 10, 10], ["行き", 50, 50], ["撮影", 40, 40], ["帰り", 50, 50], ["ドッキング", 20, 20], ["時間", 9, 10]])

    def test_score_of_an_old_record(self):
        """前の道具の記録には、得点の変化がない。最後の得点を、終わりの時刻のものとして出す"""
        self.add("truth.jsonl", json.dumps(CONFIG) + "\n", row("truth", 112.0, wall=1.0, body=[0, 0, 0, 0, 0, 0, 1]))
        self.add("running", str(os.getpid()))
        self.add("score.yaml", "trials:\n- timestamp: '2026-12-29 10:07:47'\n  start_task: 0\n  final_score: 0\n- timestamp: '2026-12-29 10:08:47'\n  start_task: 10\n  elapsed_time: 00:01:25\n  final_score: 179\n")
        self.read()
        self.assertEqual(self.of("score", "total"), [])
        os.remove(self.top + "/running")
        self.read()
        self.read()
        self.assertEqual(self.of("score", "c", "total", "elapsed"), [(112.0, 179, 85)])

    def test_contacts_in_a_row_are_one(self):
        wall = "iss::base::base_fixed_joint_lump__jpm_collision_2"
        self.add("truth.jsonl", row("contact", 50.0, other=wall), row("contact", 50.6, other=wall), row("contact", 51.2, other="laptop::link_0::collision_0"), row("contact", 60.0, other="human_pos_1::link::c"), row("contact", 70.0, other=wall))
        self.read()
        self.assertEqual(self.of("contact", "c", "other"), [(50.0, "壁"), (51.2, "laptop"), (60.0, "宇宙飛行士"), (70.0, "壁")])
        self.assertEqual(self.of("say", "text", "mark")[:2], [("壁に触れた", "bad"), ("laptop に触れた", "bad")])

    def test_flying_or_not(self):
        self.assertFalse(self.flight.flying())
        self.add("running", str(os.getpid()))
        self.assertTrue(self.flight.flying())
        with open(self.top + "/running", "w") as f:
            f.write("99999999\n")                    # 飛行の道具が、片付ける間もなく止まった
        self.assertFalse(self.flight.flying())


class Relay(unittest.TestCase):
    """どの回を見せるかと、画面との受け渡し"""

    def setUp(self):
        self.top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.top, True)

    def run_folder(self, name, age, flying=False, photo=None):
        folder = os.path.join(self.top, name)
        os.makedirs(folder + "/rcjp_log")
        with open(folder + "/rcjp_log/a.jsonl", "w") as f:
            f.write("".join(GOOD))
        if flying:
            with open(folder + "/running", "w") as f:
                f.write(str(os.getpid()))
        if photo:
            os.makedirs(folder + "/photos")
            with open(folder + "/photos/" + photo, "wb") as f:
                f.write(b"jpeg")
        os.utime(folder, (time.time() - age,) * 2)
        return folder

    def watch(self, **how):
        import monitor
        return monitor.Watch(self.top, **how)

    def test_shows_the_newest_run(self):
        self.run_folder("1231_235900_t3_s1", 100)
        self.run_folder("0101_000500_t3_s2", 10)      # 年をまたぐと、名前の順では古く見える
        self.assertEqual(self.watch().data(None, 0)["run"], "0101_000500_t3_s2")

    def test_waits_for_the_flight_after_a_start(self):
        self.run_folder("1231_100000_t3_s1", 100)
        watch = self.watch(wait=True)
        self.assertEqual((watch.data(None, 0)["run"], watch.data(None, 0)["items"]), (None, []))
        self.run_folder("1231_110000_t3_s2", 0, flying=True)
        self.assertEqual((watch.data(None, 0)["run"], watch.data(None, 0)["flying"]), ("1231_110000_t3_s2", True))

    def test_moves_to_a_new_flight(self):
        self.run_folder("1231_100000_t3_s1", 100)
        watch = self.watch()
        first = watch.data(None, 0)
        self.run_folder("1231_110000_t3_s2", 0, flying=True)
        second = watch.data(first["run"], first["n"])
        self.assertEqual((second["run"], len(second["items"])), ("1231_110000_t3_s2", second["n"]))      # 新しい回は、始めから送る

    def test_stays_on_the_flight_that_ended(self):
        folder = self.run_folder("1231_110000_t3_s2", 50, flying=True)
        watch = self.watch(wait=True)
        watch.data(None, 0)
        os.remove(folder + "/running")
        self.run_folder("1231_100000_t3_s1", 0)      # 飛んでいない回には移らない
        self.assertEqual((watch.data(None, 0)["run"], watch.data(None, 0)["flying"]), ("1231_110000_t3_s2", False))

    def test_sends_only_what_the_page_does_not_have(self):
        folder = self.run_folder("1231_110000_t3_s2", 0, flying=True)
        watch = self.watch()
        first = watch.data(None, 0)
        self.assertEqual(watch.data(first["run"], first["n"])["items"], [])
        with open(folder + "/user.log", "w") as f:
            f.write(GOOD_LOG[-1])
        self.assertEqual([i["k"] for i in watch.data(first["run"], first["n"])["items"]], ["say", "end"])

    def test_replay_keeps_to_one_run(self):
        folder = self.run_folder("1231_100000_t3_s1", 100)
        self.run_folder("1231_110000_t3_s2", 0, flying=True)
        data = self.watch(run=folder).data(None, 0)
        self.assertEqual((data["run"], data["replay"]), ("1231_100000_t3_s1", True))

    def test_tells_when_the_record_stops(self):
        folder = self.run_folder("1231_110000_t3_s2", 0, flying=True)
        now = time.time()
        with open(folder + "/truth.jsonl", "w") as f:
            f.write(row("truth", 5.0, wall=now - 9) + row("truth", 5.0, wall=now - 3))
        data = self.watch().data(None, 0)
        self.assertAlmostEqual(data["late"], 3.0, 0)
        self.assertAlmostEqual(data["still"], 6.0, 0)

    def test_pages(self):
        import monitor
        self.run_folder("1231_100000_t3_s1", 0, photo="01_equipment.jpg")
        with open(self.top + "/floor.json", "w") as f:
            f.write("[[[1, 2], [3, 4]]]")
        server = monitor.serve(self.watch(), self.top + "/floor.json")
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.assertEqual(server.server_address[0], "127.0.0.1")      # この PC の中からだけ
        port = server.server_address[1]
        data = json.loads(get(port, "/data?run=&n=0")[1])
        self.assertEqual((data["run"], data["photos"]), ("1231_100000_t3_s1", [1]))
        self.assertEqual(json.loads(get(port, "/data?run=%s&n=%d" % (data["run"], data["n"]))[1])["items"], [])
        self.assertEqual(get(port, "/photo/1"), (200, b"jpeg"))
        self.assertEqual(get(port, "/floor"), (200, b"[[[1, 2], [3, 4]]]"))
        self.assertIn(b"<html", get(port, "/")[1])
        for path in ("/photo/2", "/photo/../a", "/photo/", "/data?n=x", "/monitor.py", "/../flight.py"):
            self.assertEqual(get(port, path)[0], 404, path)

    def test_place_of_the_window(self):
        import monitor
        self.assertEqual(monitor.place(3840, 2160), (1972, 27, 1868, 1051))      # 端末の窓の右
        self.assertEqual(monitor.place(1920, 1080), (0, 27, 1920, 1053))         # 並べられない広さなら、画面いっぱい


class Window(unittest.TestCase):
    """窓を開いてから閉じるまで。Chrome は偽物"""

    def start(self, chrome):
        top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, top, True)
        os.makedirs(top + "/bin")
        os.makedirs(top + "/tmp")
        os.makedirs(top + "/1231_100000_t3_s1")
        with open(top + "/bin/google-chrome", "w") as f:
            f.write('#!/bin/bash\nprintf "%s\\n" "$@" >"$T/args"; ls "$T/tmp" >"$T/profile"\n' + chrome)
        os.chmod(top + "/bin/google-chrome", 0o755)
        env = dict(os.environ, PATH=top + "/bin:" + os.environ["PATH"], T=top, TMPDIR=top + "/tmp")
        self.run = subprocess.Popen([sys.executable, HERE + "/monitor.py", "--replay", top + "/1231_100000_t3_s1"], env=env)
        self.addCleanup(lambda: self.run.poll() is None and self.run.kill())
        return top

    def test_closing_the_window_ends_it(self):
        top = self.start('url=$(sed -n "s/^--app=//p" "$T/args"); curl -s "${url}data?n=0" >"$T/data"\n')
        self.assertEqual(self.run.wait(10), 0)
        self.assertEqual(json.loads(read(top + "/data"))["run"], "1231_100000_t3_s1")
        args = read(top + "/args").split("\n")
        self.assertIn("--user-data-dir=%s/tmp/%s" % (top, read(top + "/profile").strip()), args)      # ふだんの Chrome の設定には触れない
        self.assertEqual(os.listdir(top + "/tmp"), [])

    def test_stopping_it_closes_the_window(self):
        top = self.start('echo $$ >"$T/pid"; exec sleep 60\n')
        wait(lambda: os.path.exists(top + "/pid") and read(top + "/pid").strip(), 5)
        self.run.terminate()
        self.assertEqual(self.run.wait(10), 0)
        self.assertFalse(os.path.exists("/proc/" + read(top + "/pid").strip()))
        self.assertEqual(os.listdir(top + "/tmp"), [])


class Plan(unittest.TestCase):
    """平面図の線。本物の船内モデル（./ib2 setup が用意する）から作る"""

    def test_lines_of_the_walls(self):
        python, model = HERE + "/../.venv/bin/python", HERE + "/../data/jpm.dae"
        if not (os.path.exists(python) and os.path.exists(model)):
            self.skipTest("./ib2 setup がまだ")
        top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, top, True)
        subprocess.run([python, HERE + "/floorplan.py", model, top + "/floor.json"], check=True)
        lines = json.loads(read(top + "/floor.json"))
        self.assertTrue(100 < len(lines) < 400, len(lines))
        self.assertTrue(all(9.4 < x < 12.6 and -12.2 < y < -2.0 for line in lines for x, y in line))
        for wall in (9.92, 11.94):               # 長い側面の壁が、両方ともほぼ端から端まである
            self.assertGreater(sum(abs(a[1] - b[1]) for a, b in lines if abs(a[0] - wall) < 0.05 and abs(b[0] - wall) < 0.05), 4.0)


class Screen(unittest.TestCase):
    """画面に出る文字。本物の Chrome で開き、見えている文字を読む"""

    CAMERA = "http://127.0.0.1:1"                # だれも待ち受けていないので、映像は来ない

    def setUp(self):
        import monitor
        if not monitor.browser():
            self.skipTest("Chrome がない")
        self.top = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.top, True)
        self.results = self.top + "/results"     # Chrome の作業フォルダを、回のフォルダと取り違えないように分ける
        self.folder = self.results + "/1231_110000_t3_s2"

    def fly(self, until=999.0, flying=False, ago=0.0, names=("equipment", "ctb_1456"), photos=(1, 2), log=GOOD_LOG, journal=GOOD):
        """1回分の記録を、時刻 until まで作る。ago は、最後の記録からの秒数"""
        os.makedirs(self.folder + "/rcjp_log")
        os.makedirs(self.folder + "/photos")
        clock = lambda line: json.loads(line)["clock"]
        place = lambda c: -3.64 - 4.9 * min(1.0, max(0.0, (c - 18) / 23) if c < 70 else max(0.0, (100 - c) / 30))
        config = dict(CONFIG, competition=dict(CONFIG["competition"], fixed_object_display_name=names[0], portable_object_display_name=names[1], dummy_objects=["tape"]))
        poses = [row("truth", c, wall=time.time() - ago + (c - min(until, 112)), body=[10.93, place(c), 4.2, 0, 0, -0.7071, 0.7071], portable=[11.4, -9.1, 4.6, 0, 0, 0, 1],
                     dummy_tape=[11.8, -10.4, 4.6, 0, 0, 0, 1], human_pos_2=[11.5, -6.7, 4.9, 0, 0, 0, 1]) for c in (5 + 0.2 * i for i in range(536))]
        scores = [row("score", 17.9, final_score=10, start_task=10, elapsed_time="00:00:00"), row("score", 52.9, final_score=80, start_task=10, search_task=20, elapsed_time="00:00:00"),
                  row("score", 103.0, final_score=179, start_task=10, search_task=40, docking_task=20, time_bonus=9, elapsed_time="00:01:25")]
        for name, lines in (("truth.jsonl", [json.dumps(config) + "\n"] + [r for r in poses + scores if clock(r) <= until]), ("user.log", [r for r in log if float(re.search(r", ([\d.]+)\]", r).group(1)) <= until]),
                            ("rcjp_log/a.jsonl", [r.replace("equipment", names[0]).replace("ctb_1456", names[1]) for r in journal if clock(r) <= until])):
            with open(self.folder + "/" + name, "w") as f:
                f.write("".join(lines))
        for n in photos:
            shutil.copy(HERE + "/front.yml", "%s/photos/%02d_%s.jpg" % (self.folder, n, re.sub(r"[^\w-]", "_", names[n - 1])))      # 中身は画像でなくてよい
        if flying:
            with open(self.folder + "/running", "w") as f:
                f.write(str(os.getpid()))

    def show(self, *steps, **how):
        """画面を開き、steps（JavaScript）を順に動かしてから、見えている文字を返す"""
        import monitor
        page = read(HERE + "/monitor.html").replace("http://127.0.0.1:8555", self.CAMERA)
        page += "<script>const steps=[%s];let at=2000;for(const s of steps)setTimeout(s,at+=300);setTimeout(()=>{const t=document.body.innerText+'\\n'+[...document.querySelectorAll('svg text,svg title')].map(e=>e.textContent).join('\\n')" \
                ";document.body.innerHTML='<pre></pre>';document.querySelector('pre').textContent=t},at+700)</script>" % ",".join("()=>{%s}" % s for s in steps)
        with open(self.top + "/page.html", "w") as f:
            f.write(page)
        before, monitor.PAGE = monitor.PAGE, self.top + "/page.html"
        server = monitor.serve(monitor.Watch(self.results, **how), "/nothing")
        try:
            out = subprocess.run([monitor.browser(), "--headless=new", "--disable-gpu", "--no-first-run", "--user-data-dir=" + self.top + "/chrome", "--window-size=1920,1080", "--virtual-time-budget=9000", "--dump-dom",
                                  "http://127.0.0.1:%d/" % server.server_address[1]], capture_output=True, text=True, timeout=40).stdout
        finally:
            monitor.PAGE = before
            server.shutdown()
            server.server_close()
        return html.unescape(re.search(r"<pre>(.*?)</pre>", out, re.S).group(1))

    def has(self, text, *words):
        for w in words:
            self.assertIn(w, text)

    def test_after_the_flight(self):
        self.fly()
        text = self.show()
        self.has(text, "完了", "設定 3_2", "宇宙飛行士 1人", "13:35", "179", "/ 180", "得点の内訳", "点検エリアへ", "24秒", "equipment を撮る", "0.92 m", "4度", "報告 2/2 成功", "帰り始めた", "ドックに収まった", "再生")
        self.assertNotIn("いまの映像", text)

    def test_before_the_flight(self):
        os.makedirs(self.results + "/1231_090000_t3_s1")
        self.has(self.show(wait=True), "開始待ち", "./ib2 run", "いまの映像", "カメラの映像が来ていない")

    def test_in_flight(self):
        self.fly(until=62.5, flying=True)
        text = self.show()
        self.has(text, "帰り", "帰りの通路へ移っている", "いちばん近い物まで 0.36 m", "いまの映像", "ドッキング", "80", "14:15", "ctb_1456", "tape", "宇宙飛行士")
        for word in ("得点の内訳", "秒前の値", "止まっている", "最新へ戻る"):
            self.assertNotIn(word, text)

    def test_distance_to_go(self):
        self.fly(until=42.0, flying=True, photos=())
        self.has(self.show(), "撮影", "equipment の撮影位置へ向かっている", "あと 0.3 m", "まだ撮っていない")

    AIMS = "document.body.append('撮る物 '+[...document.querySelectorAll('#aims li')].map(e=>e.textContent).join(' ')+' 枠 '+document.querySelectorAll('.next-shot').length)"

    def test_targets(self):
        for until, how, words in ((42.0, dict(flying=True), "固定equipment撮影中 可搬ctb_1456これから 枠 1"), (55.0, dict(flying=True), "固定equipment✓ 撮影済み 可搬ctb_1456撮影中 枠 1"),
                                  (999.0, {}, "固定equipment✓ 撮影済み 可搬ctb_1456✓ 撮影済み 枠 0")):
            with self.subTest(until=until):
                shutil.rmtree(self.results, True)
                self.fly(until=until, **how)
                self.has(self.show(self.AIMS), "撮る物 " + words, *(["いまから撮る"] if until < 99 else []))

    def test_target_that_was_not_taken(self):
        self.fly(until=70.0, flying=True, journal=[r for r in GOOD if '"shot"' not in r or "equipment" in r])
        self.has(self.show(self.AIMS), "可搬ctb_1456✕ 撮れなかった 枠 0")

    def test_words_that_were_taken_away(self):
        """段階の大きな文字と、判断の記録の時刻は出さない（利用者の指定）"""
        self.fly()
        text = self.show("document.body.append('記録 '+document.querySelector('#log').textContent.replace(/\\s/g,'')+' 段階 '+document.querySelectorAll('h1:not(#side h1)').length)")
        self.assertRegex(text, r"記録 \D*ドックに収まった")
        self.has(text, "段階 0")

    def test_long_words_stay_inside(self):
        """平面図の下の大きな文が長くても、左右にはみ出さない"""
        self.fly(until=60.0, flying=True, names=("equipment", "astrobee_freeflyer"), journal=GOOD[:6] + [row("sweep", 55.0, p=SPOT)])
        text = self.show("const m=document.querySelector('#map').getBoundingClientRect(),t=[...document.querySelectorAll('#map text')].find(e=>e.textContent.startsWith('部屋を')).getBoundingClientRect();"
                         "document.body.append('幅 '+(t.width<=846*m.width/1468&&t.left>=m.left))")
        self.has(text, "部屋を回りながら、astrobee_freeflyer を探して報告している", "幅 true")

    def test_failure(self):
        self.fly(until=90.0, log=GOOD_LOG[:4] + [LOG % (90.0, "[mission] failed: ドックの前で構えられない")])
        self.has(self.show(), "失敗", "ドックの前で構えられない")

    def test_old_values(self):
        self.fly(until=62.5, flying=True, ago=9.0)
        self.assertRegex(self.show(), r"(9|1\d) 秒前の値")

    def test_record_without_an_end(self):
        self.fly(until=62.5)
        self.has(self.show(), "記録が途中で終わっている")

    def test_contact(self):
        self.fly()
        with open(self.folder + "/truth.jsonl", "a") as f:
            f.write(row("contact", 30.0, other="iss::base::collision"))
        self.has(self.show("document.body.append('赤 '+document.querySelectorAll('.hit #touched').length)"), "1 回", "異常", "壁に触れた", "0:12 壁に触れた", "赤 1")      # 0:12 のものは、平面図の印

    def test_photo_opens(self):
        self.fly()
        text = self.show("document.querySelector('#shot0 button').click()")
        self.has(text, "0:35 に撮影", "2枚のうち1枚目", "1.0 m 以内", "30度以内", "範囲内", "2回とも成功", "＋20点", "photos/01_equipment.jpg")

    def test_keys_in_the_photo(self):
        self.fly()
        press = "document.dispatchEvent(new KeyboardEvent('keydown',{key:'%s'}))"
        self.has(self.show("document.querySelector('#shot0 button').click()", press % "ArrowRight"), "2枚のうち2枚目", "photos/02_ctb_1456.jpg")
        text = self.show("document.querySelector('#shot0 button').click()", press % "Escape")
        self.has(text, "完了")
        self.assertNotIn("枚のうち", text)

    def test_looking_back(self):
        self.fly()
        text = self.show("[...document.querySelectorAll('#log button')].find(b=>b.textContent.includes('equipment を撮った')).click()")
        self.has(text, "撮影", "見返し中 0:35", "14:25", "終わりの場面へ")
        self.assertNotIn("帰り始めた", text)

    def test_mark_on_the_time_band(self):
        """見返している時刻の印は、その段階の中の、時間に合った所に出る"""
        self.fly()
        text = self.show("look(29.7);const s=document.querySelector('#phases button').getBoundingClientRect(),m=document.querySelector('#head').getBoundingClientRect();"
                         "document.body.append('印 '+Math.round(100*(m.left+m.width/2-s.left)/s.width))")
        self.assertAlmostEqual(int(re.search(r"印 (\d+)", text).group(1)), 50, delta=1)      # 行きは 17.8 から 41.7 まで

    def test_photo_that_was_not_kept(self):
        self.fly(photos=(1,))
        self.has(self.show(), "写真は残っていない")

    def test_names_are_only_text(self):
        self.fly(names=("equipment", "<i>x</i>"))
        self.has(self.show(), "<i>x</i> を撮る")

    def test_what_the_camera_sees(self):
        import front_web
        import monitor
        asked, slow = [], monitor.Watch.data

        class Live(front_web.Live):
            def after(self, count):
                asked.append(count)
                if count:                        # 1枚だけ送って終える。終わらない映像があると、Chrome の早回しの時計が進まない
                    raise OSError
                return 1, base64.b64decode("iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==")

        monitor.Watch.data = lambda *a: time.sleep(0.3) or slow(*a)      # 記録より先に、カメラの返事が届いても映ること
        self.addCleanup(setattr, monitor.Watch, "data", slow)
        self.fly(until=62.5, flying=True)
        camera = front_web.serve(0, Live(), lambda clock: None, lambda: {"age": 0.4, "found": ["ctb 0.91 No.1456", "tape 0.55"]})
        self.addCleanup(camera.server_close)
        self.addCleanup(camera.shutdown)
        self.CAMERA = "http://127.0.0.1:%d" % camera.server_address[1]
        self.has(self.show(), "0.4 秒前", "写っている物：ctb_1456、tape")
        self.assertEqual(asked, [0, 1])          # 映像につないだのは1回


def read(path):
    with open(path, errors="replace") as f:
        return f.read()


def together():
    """テストを4つずつ並べて動かす。画面のテストは、1つごとに Chrome を開くので時間がかかる"""
    names = [c + "." + n if c == "Screen" else c for c, k in globals().items() if isinstance(k, type) and issubclass(k, unittest.TestCase) for n in (unittest.getTestCaseNames(k, "test") if c == "Screen" else [""])]
    with ThreadPoolExecutor(4) as pool:
        done = list(pool.map(lambda n: subprocess.run([sys.executable, __file__, n], capture_output=True, text=True), names))
    for name, d in zip(names, done):
        print("ok  " if d.returncode == 0 else "FAIL", name, re.findall(r"Ran .*", d.stderr)[0] if d.returncode == 0 else "\n" + d.stderr)
    return int(any(d.returncode for d in done))


if __name__ == "__main__":
    unittest.main() if len(sys.argv) > 1 else sys.exit(together())
