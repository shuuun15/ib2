"""1回の飛行の記録（results/<回>）を読み、監視画面に出す項目にする。飛んでいるあいだはファイルが伸びるので、読むたびに続きだけを返す。

読む物: truth.jsonl（本当の位置、接触、得点）、rcjp_log/*.jsonl（競技プログラムの判断）、user.log（段階と警告）、score.yaml、running
項目は {"k": 種類, "c": シミュレーションの時刻, …}。種類は config start pose phase now say shot score contact end。
文は、記録から確かに言えることだけにする。
"""
import glob
import json
import os
import re

THIN = 0.2                                       # 機体の位置は、この間隔まで間引く [s]
AGAIN = 2.0                                      # 同じ物に触れた記録の間がこれより短ければ、続けて触れているとみなす [s]
ASIDE = 0.15                                     # 通る線からこれより離れていれば、横へ移っている途中とみなす [m]
LINE = re.compile(r"\[(\w+)\] \[[\d.]+(?:, ([\d.]+))?\]: (.*)")
SCORES = [("出発", ("start_task",), 10, 0), ("行き", ("navigation_outbound", "obstacle_avoidance_outbound", "safety_bonus_outbound"), 40, 10),      # 名前、足す項目、満点、宇宙飛行士1人ごとに増える満点
          ("撮影", ("search_task",), 40, 0), ("帰り", ("navigation_return", "obstacle_avoidance_return", "safety_bonus_return"), 40, 10),
          ("ドッキング", ("docking_task",), 20, 0), ("時間", ("time_bonus",), 10, 0)]


class Tail:
    """ファイルの、前に読んだ続きの行を返す。書きかけの行は次に回す"""

    def __init__(self, path):
        self.path, self.at = path, 0

    def lines(self):
        try:
            with open(self.path, "rb") as f:
                f.seek(self.at)
                text = f.read()
        except OSError:
            return []
        whole = text[:text.rfind(b"\n") + 1]
        self.at += len(whole)
        return whole.decode(errors="replace").split("\n")[:-1]


class Flight:
    def __init__(self, folder):
        self.folder = folder
        self.clock = self.wall = self.moved = 0.0       # いちばん新しい記録の、シミュレーションの時刻、実時間、時計が最後に進んだ実時間
        self.over = False
        self._new = []
        self._log, self._truth, self._journals = Tail(folder + "/user.log"), Tail(folder + "/truth.jsonl"), {}
        self._names, self._humans, self._last, self._posed, self._touched, self._scored = {}, 0, -1.0, -1.0, {}, False
        self._fixed = self._portable = ""
        self._target, self._planned, self._taken, self._shots = None, set(), set(), 0      # 撮ろうとしている物、位置を決めたことのある物、撮れた物、撮影の回数
        self._looks, self._unknown, self._swept = 0, False, False
        self._begun, self._homeward, self._state = False, False, None

    def flying(self):
        """飛行の道具（run_mission.sh）がまだ動いているか"""
        try:
            with open(self.folder + "/running") as f:
                return os.path.exists("/proc/%d" % int(f.read()))
        except (OSError, ValueError):
            return False

    def read(self):
        self._new = []
        for path in sorted(glob.glob(glob.escape(self.folder) + "/rcjp_log/*.jsonl")):
            for line in self._journals.setdefault(path, Tail(path)).lines():
                self._take(self._judged, line)
        for line in self._truth.lines():
            self._take(self._measured, line)
        for line in self._log.lines():
            self._said(re.sub(r"\x1b\[[0-9;]*m", "", line))
        if not self._scored and not self.flying():
            self._last_score()
        return self._new

    def _take(self, use, line):
        """1行分の記録を使う。読めない行のために、監視を止めない"""
        try:
            row = json.loads(line)
            self.clock = max(self.clock, row.get("clock", 0.0)) if isinstance(row, dict) else self.clock
            use(row)
        except (IndexError, KeyError, TypeError, ValueError):
            pass

    # --- 項目 ---

    def _add(self, kind, clock, **values):
        self._new.append(dict(values, k=kind, c=clock))

    def _say(self, clock, text, mark=None):
        self._add("say", clock, text=text, mark=mark)

    def _now(self, clock, text, sub=None, to=None):
        self._add("now", clock, text=text, sub=sub, to=to)

    def _phase(self, clock, big, name):
        self._add("phase", clock, big=big, name=name)

    def _end(self, clock, big, text=None):
        if not self.over:
            self.over = True
            self._add("end", clock, big=big, text=text)

    # --- 段階と警告（user.log） ---

    def _said(self, line):
        m = LINE.match(line)
        if m is None:
            died = re.match(r"\[(\w+)-\d+\] process has died", line)
            if died and died.group(1) == "rcjp_mission":
                self._end(self.clock, "失敗", "競技プログラムが落ちた")
            elif died:
                self._say(self.clock, died.group(1) + " が落ちた", "bad")
            return
        level, clock, text = m.groups()
        c = float(clock) if clock else self.clock
        self.clock = max(self.clock, c)
        if level != "INFO":
            self._say(c, text[:90], "warn" if level == "WARN" else "bad")
        if level != "INFO" or not text.startswith("[mission] "):
            return
        word, _, rest = text[len("[mission] "):].partition(": ")
        if word == "navigation on":
            self._phase(c, "準備", "準備")
            self._now(c, "ドックの前で構えている")
        elif word == "competition_start":
            names = re.search(r"take pictures of (.+?) and (.+?)\.?$", rest)
            if names is None:
                self._say(c, "競技を始められない：" + rest, "warn")
            elif not self._begun:
                self._begin(c, *names.groups())
        elif word in ("outbound", "return") and rest.startswith("time out"):
            self._say(c, "時間切れで%sを終えた" % ("行き" if word == "outbound" else "帰り"), "warn")
        elif word == "outbound" and rest:
            self._say(c, "点検エリアに着いた")
        elif word == "photos" and rest != "2/2":
            self._say(c, "撮れたのは " + rest, "warn")
        elif word == "docking":
            self._phase(c, "ドッキング", "ドッキング")
            self._say(c, "ドッキングを始めた")
            self._now(c, "ドックへ入っている")
        elif word == "complete":
            self._say(c, "完了した")
            self._end(c, "完了")
        elif word == "failed":
            self._end(c, "失敗", {"unexpected error": "想定外のエラー"}.get(rest, rest))
        elif word == "stopped":
            self._end(c, "停止", "GSE から止めた")

    # --- 本当の位置、接触、得点（truth.jsonl） ---

    def _measured(self, r):
        kind = r["kind"]
        if kind == "config":
            c = r["competition"]
            self._names = dict({"dummy_" + d: d for d in c.get("dummy_objects") or []}, portable=c["portable_object_display_name"])
            self._humans = sum(1 for v in (c.get("human_assignments") or {}).values() if v not in ("", "null", None))
            self._add("config", 0, fixed=c["fixed_object_display_name"], portable=c["portable_object_display_name"], stage=c.get("stage"), trial=c.get("trial_number"),
                      humans=self._humans, limit=c.get("time_limit", 900), full=sum(most + more * self._humans for _, _, most, more in SCORES))
        elif kind == "truth":
            if r["clock"] > self._last:
                self.moved = r["wall"]
            self.wall, self._last = r["wall"], r["clock"]
            if "body" in r and r["clock"] - self._posed >= THIN - 1e-6:
                self._posed, (x, y, z, w) = r["clock"], r["body"][3:]
                self._add("pose", r["clock"], p=r["body"][:3], f=[1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w)],      # f はカメラ（機体の +x）の向き
                          humans=[v[:3] for k, v in sorted(r.items()) if k.startswith("human_pos_")], things={n: r[k][:3] for k, n in self._names.items() if k in r})
        elif kind == "contact":
            name = r["other"].split("::")[0]
            name = "壁" if name == "iss" else "宇宙飛行士" if re.match("human|person", name) else name
            if r["clock"] - self._touched.get(name, -9.0) > AGAIN:
                self._add("contact", r["clock"], other=name)
                self._say(r["clock"], name + ("に触れた" if name in ("壁", "宇宙飛行士") else " に触れた"), "bad")
            self._touched[name] = r["clock"]
        elif kind == "score":
            self._score(r["clock"], r)

    def _score(self, clock, r):
        self._scored = True
        h, m, s = (int(v) for v in str(r.get("elapsed_time") or "0:0:0").split(":"))
        self._add("score", clock, total=int(r["final_score"]), elapsed=h * 3600 + m * 60 + s or None,      # 経過時間は、採点が終わったときに書かれる
                  parts=[[name, sum(int(r.get(k) or 0) for k in keys), most + more * self._humans] for name, keys, most, more in SCORES])

    def _last_score(self):
        """得点の変化が記録にない回（前の道具で飛ばした回）は、最後の得点だけを出す"""
        try:
            with open(self.folder + "/score.yaml") as f:
                last = re.split(r"^- ", f.read(), flags=re.M)[-1]
            self._score(self.clock, dict(re.findall(r"^\s*(\w+): '?([^'\n]*)", last, re.M)))
        except (OSError, KeyError, ValueError):
            pass

    # --- 競技プログラムの判断（rcjp_log） ---

    def _judged(self, r):
        kind, c = r["kind"], r["clock"]
        if kind == "targets":
            self._begin(c, r["fixed"], r["portable"], r.get("place"))
        elif kind in ("outbound", "return"):
            self._crossing(c, r)
        elif kind == "ready":
            self._say(c, self._portable + " を見つけた")
        elif kind == "home":
            if self._looks == 4 and not self._unknown and self._portable not in self._taken:      # 1周見回しても見つからないとき。撮影は続く
                self._look(c, self._portable, "帰りの出発点へ移って、もう1周見回す")
            else:
                self._head_home(c)
                self._now(c, "帰りの出発点へ向かっている", to=r["end"])
        elif kind == "docked":
            self._say(c, "ドックに収まった")
            self._now(c, "ドックに収まった")
        elif kind == "error":
            self._say(c, "撮影の途中でエラー：" + r["text"].strip().split("\n")[-1][:80], "bad")
        elif kind == "shot":
            self._shot(c, r)
        elif kind == "confirm":                  # 確かでない箱へ向かう前に、2眼を向けて（だめなら見回して）確かめた
            self._look(c, self._portable, "%s を2眼で確かめた（%s）" % (self._portable, "見つかった" if r["turned"] else "見回して見つかった" if r["seen"] else "見つからない"))
        elif kind == "nearer":
            self._say(c, r["target"] + " の報告が続けて失敗したので、近づく")
        elif kind in ("plan", "reroute", "search", "look around", "switch", "floats", "sweep"):
            self._photo(kind, c, r, r.get("target", self._portable))

    def _begin(self, c, fixed, portable, place=None):
        """競技の始まり。飛んでいるあいだは、ログの行が先に届き、固定対象の位置（place）は判断の記録で届く"""
        self._fixed, self._portable = fixed, portable
        self._add("start", c, place=place)
        if not self._begun:
            self._begun = True
            self._phase(c, "行き", "点検エリアへ")
            self._say(c, "指示：%s と %s を撮る" % (fixed, portable))

    def _crossing(self, c, r):
        out = r["kind"] == "outbound"
        if not out:
            self._head_home(c)
        state = "wait" if r["waiting"] else "stuck" if r["stuck"] > 3 else None
        if state != self._state and state:
            self._say(c, "道が空くのを待つ" if state == "wait" else "進めないので、道を探し直す")
        self._state = state
        aside = max(abs(r["p"][0] - r["lane"][0]), abs(r["p"][2] - r["lane"][1])) > ASIDE
        near = "いちばん近い物まで %.2f m" % r["thing"] if r["thing"] < 9 else "近くに物はない"
        if state == "wait":
            self._now(c, "道が空くのを待っている", near)
        elif state == "stuck":
            self._now(c, "進めないので、道を探し直している", "%.0f 秒進んでいない" % r["stuck"])
        elif aside:
            self._now(c, "横へ移りながら進んでいる" if out else "帰りの通路へ移っている", near)
        else:
            self._now(c, "点検エリアへ向かっている" if out else "ドックへ向かっている", near)

    def _head_home(self, c):
        if not self._homeward:
            self._homeward = True
            self._phase(c, "帰り", "帰る")
            self._say(c, "帰り始めた")

    def _aim(self, c, target):
        if target != self._target:
            self._target = target
            self._phase(c, "撮影", target + " を撮る")

    def _look(self, c, target, text):
        self._aim(c, target)
        self._say(c, text)
        self._now(c, text)

    def _photo(self, kind, c, r, target):
        if kind == "plan":
            self._aim(c, target)
            self._say(c, "%s の撮影位置を%s" % (target, "決め直した" if target in self._planned else "決めた"))
            self._planned.add(target)
            self._now(c, target + " の撮影位置へ向かっている", to=r["p"])
        elif kind == "reroute":
            self._look(c, target, "道がふさがってきたので、%s の撮影位置を選び直した" % target)
            self._now(c, target + " の撮影位置へ向かっている", to=r["p"])
        elif kind == "search":
            text = target + " が正面カメラに写らないので、見回す"
            if r["count"] == 0:
                self._say(c, text)
            self._now(c, text)
        elif kind == "look around":
            self._looks = r["count"]
            self._look(c, target, "%s を探して、その場で見回す（%d回目）" % (target, r["count"]))
        elif kind == "switch":
            self._unknown = True
            self._look(c, target, target + " を、学習していない物とみなして探す")
        elif kind == "floats":
            self._unknown = True
            self._look(c, target, "浮いている物を%dつ見つけた。確かな順に撮ってみる" % len(r["found"]))
        else:
            self._unknown = True
            self._aim(c, target)
            if not self._swept:
                self._say(c, "部屋を回りながら、%s を探して報告する" % target)
            self._swept = True
            self._now(c, "部屋を回りながら、%s を探して報告している" % target, to=r["p"])

    def _shot(self, c, r):
        target, measured = r["target"], r["distance"] > 0      # 部屋を回りながら撮れたときは、距離と向きを測っていない
        self._aim(c, target)
        self._shots += 1
        self._add("shot", c, n=self._shots, target=target, reported=r["reported"], tried=r["tried"], wrong=r["wrong"],
                  distance=r["distance"] if measured else None, angle=r["angle"] if measured else None)
        text = target + (" を撮った" if r["reported"] else " ではない箱だった" if r["wrong"] else " を撮れなかった")
        self._say(c, text, None if r["reported"] else "warn")
        self._now(c, text)
        if r["reported"]:
            self._taken.add(target)
