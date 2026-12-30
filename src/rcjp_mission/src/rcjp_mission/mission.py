"""競技の手順と、飛行の記録。"""
import json
import os
import re
import time

import numpy as np

from rcjp_mission.control import dock_to_iss, stereo_facing
from rcjp_mission.route import Crossing
from rcjp_mission.spots import fixed_target

# ===== 飛行の記録 =====

def plain(x):
    """numpy の値を、JSON に書ける形にする"""
    if isinstance(x, np.ndarray):
        return plain(x.tolist())                             # 0次元の配列は、リストではなく数になる
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, dict):
        return {k: plain(v) for k, v in x.items()}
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
        self._file.write(json.dumps(line, ensure_ascii=False, default=str) + "\n")      # 書けない値があっても、競技は止めない


# ===== 競技の手順 =====

DOCK_FRONT = dock_to_iss([0.25, 0, 0])        # ドックの前方 25 cm。始まりと終わりの位置
HOME_Y = -4.09                                # ナビゲーションエリアを抜けて、帰りを終える所
INSIDE_Y = -9.0                               # 点検エリアに入って、撮影を始める所
OUT, HOME = np.array([0, -1.0, 0]), np.array([0, 1.0, 0])      # 行きと帰りの向き
START_ATTEMPTS = 30


class MissionError(Exception):
    """手順を続けられない。"""


def read_instruction(text):
    """指示の文から、固定対象と可搬対象の名前を、書かれたとおりに取り出す。文を読めなければ、どちらも空にする。

    知らない名前でも止めない（可搬対象には、公開されていない物もある）。撮れなくても、往復の点は取れる。
    """
    m = re.search(r"take pictures of (.+?) and (.+?),?(?: and return)?\.?$", text.strip(), re.IGNORECASE)
    fixed, portable = m.groups() if m else ("", "")
    return (portable, fixed) if fixed_target(portable) is not None else (fixed, portable)


class Mission:
    """start_competition() は（受け付けられたか, 応答の文）を返す。"""

    def __init__(self, robot, vision, photographer, start_competition, say=lambda text: None, log=lambda kind, **k: None):
        self._robot, self._vision, self._photographer = robot, vision, photographer
        self._start_competition, self._say, self._log = start_competition, say, log
        self._space = None                    # 行きに作った地図

    def run(self):
        robot = self._robot
        self._prepare()
        fixed, portable = read_instruction(self._start())
        self._say("target: {} and {}".format(fixed, portable))
        self._photographer.aim(fixed, portable)

        self._cross("outbound", -1, INSIDE_Y, leave=self._photographer.ready)
        done = self._photographer.run()
        self._say("photos: {}/2".format(done))
        self._cross("return", 1, HOME_Y, beyond=DOCK_FRONT)
        self._say("docking")
        robot.fly_to(DOCK_FRONT, stereo_facing(HOME), limit=60.0)
        self._log("docked", p=robot.p, now=robot.now, bumps=robot.bumps)
        robot.give()

    def _prepare(self):
        """競技を始める前に済ませる準備。自前の制御に切りかえ、2眼カメラを進む向きへ向ける"""
        robot = self._robot
        self._say("navigation on")
        robot.navigation_on()
        error = robot.go(DOCK_FRONT, [0, 0, 0, 1.0])
        self._say("dock front ({:.2f} m)".format(error))
        robot.take()
        self._vision.start()
        if not robot.fly_to(DOCK_FRONT, stereo_facing(OUT), limit=60.0):
            raise MissionError("ドックの前で構えられない")

    def _start(self):
        for _ in range(START_ATTEMPTS):
            accepted, message = self._start_competition()
            self._say("competition_start: {}".format(message))
            if accepted:
                self._robot.start_clock()
                return message
            self._robot.wait(1.0)
        raise MissionError("/competition_start が受け付けられない")

    def _cross(self, name, s, goal, **onward):
        """片道を飛ぶ。onward は、線で止まらずに次へ向かうための条件（Crossing の beyond か leave）"""
        self._say(name)
        space = self._space.again(self._robot.p, self._robot.now) if self._space else None
        crossing = Crossing(self._robot, s, goal, space=space, report=lambda **k: self._log(name, **k), **onward)
        arrived = crossing.fly()
        self._space = crossing.space
        self._photographer.people = list(crossing.space.people.centers(self._robot.now).values())
        self._say("{}: {} ({:.0f} s)".format(name, "arrived" if arrived else "time out", self._robot.now))
