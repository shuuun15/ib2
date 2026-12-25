"""宇宙飛行士や荷物をよけて、片道を止まらずに飛ぶ。ROS に依存しない。座標は iss_body。

robot に頼むのは次の3つだけで、試験場のロボットと本物のロボットで使い方をそろえる。
  look(f)              2眼カメラを向き f へ向け、いちばん新しい View を返す。届いていなければ None
  follow(policy, sec)  sec 秒のあいだ、policy(位置, 速度) が返す速度で飛ぶ
  p, v, now            位置、速度、競技を始めてからの時刻
"""
import numpy as np

from rcjp_mission.route import CYCLE, LEVELS, choose, descend, look_at, steer, thing_margin, time_to_go
from rcjp_mission.space_map import SpaceMap

GIVE_UP = {-1: 700.0, 1: 820.0}               # 飛ぶのをやめる時刻 [s]
PUSH = {-1: 400.0, 1: 650.0}                  # 条件なしで進み始める時刻 [s]。着けない損のほうが、触れる減点より大きい


class Crossing:
    """片道。s は進む向き（行き -1、帰り +1）、goal は着く所の y。"""

    def __init__(self, robot, s, goal, space=None, report=lambda **k: None):
        self._robot, self._s, self._goal, self._report = robot, s, goal, report
        self.space = space or SpaceMap(robot.p, robot.now)
        self._front = np.array([0, s, 0.0])
        self._last = self._field = None
        self._cycles = 0
        self._best = (goal - robot.p[1]) * s
        self._slow = robot.now

    def _stuck(self):
        """進めていない時間 [s]。50 cm 進むと 60 秒ぶん戻る"""
        left = (self._goal - self._robot.p[1]) * self._s
        self._slow = min(self._robot.now, self._slow + 120.0 * max(self._best - left, 0.0))
        self._best = min(self._best, left)
        return self._robot.now - self._slow

    def cycle(self):
        """1回ぶん（見る → 地図 → 残り時間 → 動き → カメラの向き）を計算し、その動きを返す。画像が届いていなければ None"""
        robot, s, goal, space = self._robot, self._s, self._goal, self.space
        stuck = self._stuck()
        push = robot.now > PUSH[s]
        level = next(x for x in LEVELS if stuck < x.until)
        space.trust, space.keep = level.trust, level.margin
        view = robot.look(self._front)
        if view is None:
            return None
        p, v = robot.p, robot.v
        space.add(view, robot.now, p)
        space.prepare(p, s)
        margin = thing_margin(space, level)
        if self._field is None or self._cycles % 3 == 0:
            self._field = time_to_go(space, s, goal, margin, level, stuck, push)
        way = descend(self._field, p)
        self._last = choose(space, self._field, p, v, s, goal, margin, level, self._last, way, push)
        self._front = look_at(space, way, self._last.path, p, s, stuck)
        self._cycles += 1
        thing, wall, center, _ = space.gaps(p)
        self._report(t=robot.now, p=p, v=v, lane=self._last.lane, speed=self._last.speed, safe=self._last.safe,
                     stuck=stuck, thing=thing, wall=wall, center=center, people=space.centers, offset=space.offset,
                     noise=space.noise, front=self._front)
        return self._last

    def arrived(self):
        left = (self._goal - self._robot.p[1]) * self._s
        return left < 0.05 and np.linalg.norm(self._robot.v) < 0.03

    def fly(self, stopped=lambda: False):
        """着いたら True。時間切れか、stopped() が True になったら False"""
        while self._robot.now < GIVE_UP[self._s] and not stopped():
            move = self.cycle()
            if move is None:
                self._robot.follow(lambda p, v: np.zeros(3), 0.2)
                continue
            self._robot.follow(lambda p, v: steer(p, v, move.lane, move.speed, self._s, self._goal, 0.1)[0], CYCLE)
            if self.arrived():
                return True
        return False
