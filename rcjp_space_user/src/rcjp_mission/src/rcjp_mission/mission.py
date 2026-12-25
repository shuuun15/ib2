"""競技の手順。ドック → 点検エリア → 撮影 → ドック。ROS に依存しない。"""
import re

import numpy as np

from rcjp_mission.avoid import Crossing
from rcjp_mission.detect import CLASSES
from rcjp_mission.geometry import dock_to_iss, stereo_facing
from rcjp_mission.spots import FIXED

DOCK_FRONT = dock_to_iss([0.25, 0, 0])        # ドックの前方 25 cm。始まりと終わりの位置
GATE = np.array([10.936, -4.09, 4.82])        # ナビゲーションエリアの手前
INSIDE_Y = -9.0                               # 点検エリアに入って、撮影を始める所
OUT, HOME = np.array([0, -1.0, 0]), np.array([0, 1.0, 0])      # 行きと帰りの向き
START_ATTEMPTS = 30


class MissionError(Exception):
    """手順を続けられない。"""


def read_instruction(text):
    """指示の文から、固定対象と可搬対象の名前を取り出す。"""
    m = re.search(r"take pictures of (\S+) and (\S+?),?(?: and return)?\.?$", text.strip())
    if not m:
        raise MissionError("指示を読めない: {}".format(text))
    fixed, portable = m.groups()
    if portable in FIXED:
        fixed, portable = portable, fixed
    if fixed not in FIXED or not any(portable.startswith(c) for c in CLASSES[1:]):
        raise MissionError("知らない対象: {} と {}".format(fixed, portable))
    return fixed, portable


class Mission:
    """start_competition() は（受け付けられたか, 応答の文）を返す。"""

    def __init__(self, robot, vision, photographer, start_competition, say=lambda text: None, log=lambda kind, **k: None):
        self._robot, self._vision, self._photographer = robot, vision, photographer
        self._start_competition, self._say, self._log = start_competition, say, log

    def run(self):
        robot = self._robot
        self._prepare()
        fixed, portable = read_instruction(self._start())
        self._say("target: {} and {}".format(fixed, portable))

        robot.fly_to(GATE, stereo_facing(OUT), passing=True, limit=60.0)
        self._cross("outbound", -1, INSIDE_Y)
        done = self._photographer.run(fixed, portable)
        self._say("photos: {}/2".format(done))
        self._cross("return", 1, GATE[1])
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

    def _cross(self, name, s, goal):
        self._say(name)
        crossing = Crossing(self._robot, s, goal, report=lambda **k: self._log(name, **k))
        arrived = crossing.fly()
        self._photographer.people = list(crossing.space.people.centers(self._robot.now).values())
        self._say("{}: {} ({:.0f} s)".format(name, "arrived" if arrived else "time out", self._robot.now))
