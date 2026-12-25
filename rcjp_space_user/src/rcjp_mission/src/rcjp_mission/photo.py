"""撮影。固定対象を先に、可搬対象をあとに撮る。ROS に依存しない。座標は iss_body。

採点は、撮ったと報告した時の距離（1.0 m 以内）と角度（正面から 30 度以内）で決まる。そこで、対象に正面カメラを
向けたまま近づき、条件に余裕をもって入ったら、止まるのを待たずに報告する。
"""
import time

import numpy as np

from rcjp_mission.detect import ASTRONAUT, CLASSES, locate
from rcjp_mission.geometry import main_facing, stereo_facing, unit
from rcjp_mission.spots import FIXED, Paths, Room, plan, return_point
from rcjp_mission.stereo import MAIN_CAMERA

REPORT_RANGE, REPORT_ANGLE = 0.94, 24.0       # 報告する条件 [m, 度]。採点の条件に余裕をもたせる
LOOK_EVERY = 0.2                              # 正面カメラの画像を調べる間隔 [s]
REPORT_EVERY = 0.8                            # 報告の間隔（実時間）[s]。採点側は 0.1 秒おきに結果を見る
REPORTS = 2                                   # 成功した報告を送る回数。採点側が1回を取りこぼすことがあるため
FIXED_REACH, PORTABLE_REACH = 0.85, 0.75      # 撮影位置から対象までの距離の上限 [m]
SHOT_LIMIT, PORTABLE_LIMIT = 100.0, 180.0     # 1つの対象、可搬対象全体にかける時間の上限 [s]
HOME_FACE = np.array([-1.0, 0, 0])            # 2眼が帰りの向き（+y）を見るときの、正面の向き
BACK = np.array([0, 1.0, 0])


def degrees_between(a, b):
    return float(np.degrees(np.arccos(np.clip(unit(a) @ unit(b), -1, 1))))


class Shot:
    """撮る物1つ分"""

    def __init__(self, name, p, now, thing=None):
        self.name, self.p, self.started = name, np.array(p, float), now
        self.thing = thing                    # 可搬対象の記録（objects.Thing）。固定対象なら None
        self.reported = 0                     # 成功した報告の回数
        self.tried = 0
        self.seen = -np.inf                   # 正面カメラに最後に写った時刻
        self.checked = -np.inf
        self.number, self.wrong = 0.0, False  # 番号の合い具合と、違う箱だとわかったか
        self.next_report = 0.0                # 次に報告してよい実時間

    @property
    def over(self):
        return self.reported >= REPORTS or self.wrong


class Photographer:
    """robot（位置と飛び方）、vision（見えたもの）、report(名前) → 成功したか、を使って撮る。"""

    def __init__(self, robot, vision, report, log=lambda kind, **k: None):
        self._robot, self._vision, self._report, self._log = robot, vision, report, log
        self._room = Room()
        self._searching = False               # 見失って見回しているあいだ True
        self.people = []                      # 宇宙飛行士の中心（よける物に加える）

    def run(self, fixed, portable):
        """2つを撮り、帰りの出発点へ向かい始める。返り値は撮れた数"""
        number = portable[4:] if portable.startswith("ctb") else None
        cls = next(i for i, c in enumerate(CLASSES) if portable.startswith(c))
        self._vision.number = number
        done = self._take_fixed(fixed, cls) + self._take_portable(portable, cls)
        self._go_home()
        return done

    # --- 撮る順番 ---

    def _take_fixed(self, name, cls):
        robot = self._robot
        targets = [(FIXED[name], FIXED_REACH)]
        found = self._candidates(cls)
        things = self._things(found[0] if found else None)
        if found:                             # 可搬対象が見つかっていれば、その次の動きまで考えて位置を選ぶ
            targets.append((found[0].p, PORTABLE_REACH))
            things.append((found[0].p, cls))
        stop = plan(self._room, robot.p, self._front(), targets, things, self._end())
        shot = Shot(name, FIXED[name], robot.clock)
        self._log("plan", target=name, p=stop and stop.p, via=stop and stop.via, seconds=stop and stop.seconds,
                  portable=found[0].p if found else None)
        if stop:
            self._shoot(shot, stop)
        return int(shot.reported > 0)

    def _take_portable(self, name, cls):
        robot = self._robot
        tried, start, looks = [], robot.clock, 0
        while robot.clock - start < PORTABLE_LIMIT and len(tried) < 5:
            found = self._candidates(cls, tried)
            if not found:
                if looks == 4:                # 1周見回しても見つからない
                    break
                looks += 1
                self._log("look around", count=looks)
                self._look_around()
                continue
            thing = found[0]
            things = self._things(thing) + [(thing.p, cls)]
            stop = plan(self._room, robot.p, self._front(), [(thing.p, PORTABLE_REACH)], things, self._end())
            self._log("plan", target=name, p=stop and stop.p, via=stop and stop.via, seconds=stop and stop.seconds,
                      portable=thing.p, age=robot.clock - thing.last, number=thing.number)
            shot = Shot(name, thing.p, robot.clock, thing)
            if stop:
                self._shoot(shot, stop)
            if shot.reported:
                return 1
            tried.append((thing, robot.clock, shot.wrong))
        return 0

    def _candidates(self, cls, tried=()):
        """可搬対象らしい物を、確かな順に返す。あきらめた物も、そのあとで新しく見えたら、もう一度候補にする"""
        def given_up(t):
            return any(t is u and (wrong or t.last <= when + 0.3) for u, when, wrong in tried)
        found = [t for t in list(self._vision.objects.things)
                 if t.cls == cls and t.votes[cls] > 0.6 and t.p[1] < -7.2 and not given_up(t)]
        return sorted(found, key=lambda t: -t.number if self._vision.number else -t.votes[cls])

    def _things(self, but=None):
        """よける物。but は除く"""
        return ([(t.p, t.cls) for t in list(self._vision.objects.things) if t is not but and t.count >= 2]
                + [(p, ASTRONAUT) for p in self.people])

    def _end(self):
        return return_point(self._room, self._things()), HOME_FACE

    def _front(self):
        """今の正面の向き"""
        body = self._robot.body()
        return body[:3, 0] if body is not None else np.array([1.0, 0, 0])

    # --- 飛びながら撮る ---

    def _shoot(self, shot, stop):
        robot = self._robot
        for p in (*stop.via, stop.p):
            robot.fly_to(p, done=lambda: self._step(shot), passing=p is not stop.p, limit=40.0)
            if shot.over:
                break
        looks = 0
        while not shot.over and robot.clock - shot.started < SHOT_LIMIT:
            if self._hold(shot, 1.5):
                break
            r, angle = self._offset(shot.p)
            if shot.thing is not None and robot.clock - shot.seen > 4.0:
                if looks == 6:
                    break
                self._search(shot, looks)
                looks += 1
            elif angle <= REPORT_ANGLE and r > 0.6:      # 写っているのに撮れないときは、近づく
                robot.fly_to(robot.p + min(0.2, r - 0.5) * unit(shot.p - robot.p), done=lambda: self._step(shot), limit=20.0)
            elif angle <= REPORT_ANGLE:
                break
        if not shot.over:                     # それでもだめなら、そのまま報告してみる（失敗しても減点はない）
            for _ in range(3):
                self._try_report(shot)
                robot.wait(REPORT_EVERY)
        r, angle = self._offset(shot.p)
        self._log("shot", target=shot.name, reported=shot.reported, tried=shot.tried, wrong=shot.wrong, number=shot.number,
                  p=shot.p, distance=r, angle=angle, seconds=robot.clock - shot.started)

    def _hold(self, shot, sec):
        """その場で sec 秒（実時間）まで待つ"""
        end = time.time() + sec
        while time.time() < end:
            if self._step(shot):
                return True
            self._robot.wait(0.01)
        return False

    def _step(self, shot):
        """1回分。対象を見て位置を直し、正面を向け、条件に入っていれば報告する。終わったら True"""
        if shot.thing is not None:
            self._see(shot)
        if shot.over:
            return True
        if not self._searching:
            self._robot.face(main_facing(shot.p - self._robot.p))
        r, angle = self._offset(shot.p)
        if r <= REPORT_RANGE and angle <= REPORT_ANGLE and (shot.thing is None or np.isfinite(shot.seen)):
            self._try_report(shot)
        return shot.over

    def _try_report(self, shot):
        if time.time() < shot.next_report:
            return
        shot.next_report = time.time() + REPORT_EVERY
        ok = self._report(shot.name)
        if ok is None:                        # サービスがまだない
            return
        shot.tried += 1
        shot.reported += bool(ok)

    def _offset(self, p):
        """機体から点 p までの距離 [m] と、正面からの角度 [度]（採点と同じ式）"""
        body = self._robot.body()
        if body is None:
            return np.inf, 180.0
        d = np.asarray(p) - body[:3, 3]
        return float(np.linalg.norm(d)), degrees_between(d, body[:3, 0])

    def _see(self, shot):
        """可搬対象が正面カメラに写っていれば、位置を直す。箱なら番号も読む"""
        frame = self._vision.cameras.main()
        if frame is None or frame[0] - shot.checked < LOOK_EVERY:
            return
        stamp, rgb = frame
        shot.checked = stamp
        body = self._robot.body(stamp)
        if body is None:
            return
        if shot.thing.last > max(shot.started, shot.seen) + 0.3:      # 2眼で新しく見えたら、その位置を使う
            shot.p = shot.thing.p.copy()
        d = shot.p - body[:3, 3]
        if not self._searching and (np.linalg.norm(d) > 1.6 or degrees_between(d, body[:3, 0]) > 75):
            return                                                    # まだ画面に入らない
        camera = body @ MAIN_CAMERA
        toward, best = shot.p - camera[:3, 3], None
        for found in self._vision.find(rgb):
            if found.cls != shot.thing.cls:
                continue
            r = locate(found, None, camera)[0] - camera[:3, 3]
            far, angle = np.linalg.norm(r), degrees_between(r, toward)
            if angle > 35 and self._is_another(camera[:3, 3] + r, shot):
                continue
            number = self._vision.read(rgb, found.box)
            key = angle + 90 * (number < -0.3)
            if best is None or key < best[0]:
                best = key, angle, far, r / far, number
        if best is None:
            return
        _, angle, far, r, number = best
        shot.number += number
        if shot.number < -1.5:                # 何度も違う番号に読めた箱は、あきらめる
            shot.wrong = True
            return
        # 距離は今までの値を使う。向きが大きくずれたときと、見かけの大きさからずっと近いとわかるときだけ替える
        known = np.linalg.norm(toward)
        shot.p = camera[:3, 3] + r * max(0.3, far if angle > 35 or known > 1.3 * far else known)
        shot.seen = stamp

    def _is_another(self, p, shot):
        """点 p に見えた物が、同じ種類の別の物に近いか"""
        return any(np.linalg.norm(p - t.p) < np.linalg.norm(p - shot.p) for t in list(self._vision.objects.things)
                   if t is not shot.thing and t.cls == shot.thing.cls and t.votes[t.cls] > 1.0)

    # --- 探す ---

    def _search(self, shot, count):
        """対象が正面カメラに写らないときに、左右と上下を見回す"""
        self._log("search", target=shot.name, count=count)
        f = unit(shot.p - self._robot.p)
        side = unit(np.cross(f, [0, 0, 1.0]))
        yaw, pitch = ((0.6, 0), (-0.6, 0), (0, 0.6), (0, -0.6), (1.2, 0), (-1.2, 0))[count]
        f = f * np.cos(yaw) + side * np.sin(yaw)
        f = f * np.cos(pitch) + np.array([0, 0, 1.0]) * np.sin(pitch)
        seen, self._searching = shot.seen, True
        try:
            self._robot.fly_to(self._robot.p, main_facing(f), done=lambda: self._step(shot) or shot.seen > seen, limit=15.0)
        finally:
            self._searching = False

    def _look_around(self):
        """2眼カメラを 90 度回す"""
        f = np.cross([0, 0, 1.0], self._robot.body()[:3, 1] * [1, 1, 0])
        self._robot.fly_to(self._robot.p, stereo_facing(unit(f)), limit=20.0)
        self._robot.wait(1.0)

    def _go_home(self):
        """帰りの出発点へ向かう。2眼が帰りの向きを見て、地図の範囲に入ったら、止まらずに次へ渡す"""
        robot, things = self._robot, self._things()
        end, home = return_point(self._room, things), stereo_facing(BACK)
        via = Paths(self._room, things).via(robot.p, end)
        self._log("home", end=end, via=via)
        for p in via:
            robot.fly_to(p, home, passing=True, limit=40.0)

        def ready():
            body = robot.body()
            return robot.p[1] > -9.3 and body is not None and degrees_between(body[:3, 1], BACK) < 20
        robot.fly_to(end, home, done=ready, limit=40.0)
