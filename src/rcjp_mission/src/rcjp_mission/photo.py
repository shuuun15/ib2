"""撮影。固定対象を先に、可搬対象をあとに撮る。ROS に依存しない。座標は iss_body。

採点は、撮ったと報告した時の距離（1.0 m 以内）と角度（正面から 30 度以内）で決まる。そこで、対象に正面カメラを
向けたまま近づき、条件に余裕をもって入ったら、止まるのを待たずに報告する。
"""
import re
import time

import numpy as np

from rcjp_mission.camera import ASTRONAUT, class_of, CLASSES, FOCAL, locate, MAIN_CAMERA, SIZE
from rcjp_mission.control import carried, course, main_facing, stereo_facing, unit
from rcjp_mission.route import is_clear, LEVELS, thing_margin
from rcjp_mission.world import RADIUS
from rcjp_mission.spots import around, ASIDE, EXTENT, fixed_target, GAP, Paths, plan, return_point, Room

REPORT_RANGE, REPORT_ANGLE = 0.94, 24.0       # 報告する条件 [m, 度]。採点の条件に余裕をもたせる
LOOK_EVERY = 0.2                              # 正面カメラの画像を調べる間隔 [s]
REPORT_EVERY = 0.8                            # 報告の間隔（実時間）[s]。採点側は 0.1 秒おきに、最後の結果だけを読む
REPORTS = 2                                   # 成功した報告を送る回数。採点側が1回を取りこぼすことがあるため
FIXED_REACH, PORTABLE_REACH = 0.85, 0.75      # 撮影位置から対象までの距離の上限 [m]
MOVED = 0.25                                  # 対象の位置の見積もりがこれだけ変わったら、撮影位置を選び直す [m]
RECHECK = 1.0                                 # 飛んでいる道を、物の今の位置で見直す間隔 [s]
CLOSER = 0.05                                 # 物や壁に、決めた距離よりこれだけ近づく道なら引き直す [m]
SURE_RANGE, SURE_ANGLE = 0.80, 15.0           # この中に入っているのに失敗した報告は、位置か箱を間違えているしるし [m, 度]
WRONG_NUMBER = -1.5                           # 番号の合い具合がこれより低い箱は、違う箱とみなす
SAME_BOX = 0.65                               # 端だけが写った箱の中心は、0.5 m ほどずれる。別の箱なら、これより近くには並ばない [m]
SHOT_LIMIT, PORTABLE_LIMIT = 100.0, 180.0     # 1つの対象、可搬対象全体にかける時間の上限 [s]
READY_Y = -7.0                                # 行きの途中で撮影へ移るのは、ここを過ぎてから。点検エリアの手前の物が、2眼で測れる近さに入る
READY_REACH = 2.8                             # 1つ目の撮影位置までが、これより近いときだけ移る [m]
READY_VOTES, READY_NUMBER = 2.0, 3.0          # 可搬対象を見つけた、番号を読めた、とみなす値（どちらも、3〜4枚に写った分）
HOME_FACE = np.array([-1.0, 0, 0])            # 2眼が帰りの向き（+y）を見るときの、正面の向き
BACK = np.array([0, 1.0, 0])
MAP_Y = -9.3                                  # ここより手前なら、帰りの地図の範囲に入っている
START_Y = -9.0                                # 奥から帰り始めるときに向かう面。人が入りうる所（y > -8.85）は、まだ見ていないので入らない
MIDDLE = 4.82                                 # 部屋の中ほどの高さ [m]


def degrees_between(a, b):
    return float(np.degrees(np.arccos(np.clip(unit(a) @ unit(b), -1, 1))))


class Shot:
    """撮る物1つ分"""

    def __init__(self, name, p, now, thing=None, cls=None, station=None):
        self.name, self.p, self.started = name, np.array(p, float), now
        self.thing, self.cls = thing, cls     # 可搬対象の記録（objects.Thing）と種類。固定対象なら None
        self.station = station                # 位置 p が、いつのきぼうの姿勢（Robot.station）に合わせてあるか
        self.reported = 0                     # 成功した報告の回数
        self.tried, self.failed = 0, 0        # 報告した回数と、位置を直してから続けて失敗した回数
        self.missed = 0                       # 同じく、報告の条件の中で、正面にあるのに失敗した回数（距離を疑うのに使う）
        self.seen = -np.inf                   # 正面カメラに最後に写った時刻
        self.checked = -np.inf
        self.number, self.wrong = 0.0, False  # 番号の合い具合と、違う箱だとわかったか
        # 見積もった中心まで、これより近づかない距離 [m]
        self.near = max(0.5, EXTENT[CLASSES[cls]] + RADIUS + GAP) if thing is not None else 0.5

    @property
    def over(self):
        return self.reported >= REPORTS or self.wrong


class Photographer:
    """robot（位置と飛び方）、vision（見えたもの）、report(名前) → 成功したか、を使って撮る。"""

    def __init__(self, robot, vision, report, log=lambda kind, **k: None):
        self._robot, self._vision, self._report, self._log = robot, vision, report, log
        self._room = Room()
        self._searching = False               # 見失って見回しているあいだ True
        self._next_report = 0.0               # 次に報告してよい実時間。別の対象でも間を空ける
        self.people = []                      # 宇宙飛行士の中心（よける物に加える）
        self._first = None                    # ready で決めた、1つ目の撮影位置
        self._rechecked = -np.inf             # 道を最後に見直した時刻

    def aim(self, fixed, portable):
        """撮る2つを決める。箱の番号は、ここから2眼で読み始める。箱は行きのあいだも写っているので、出発の時に呼ぶ"""
        self._fixed, self._place = fixed, fixed_target(fixed)
        self._portable, self._cls = portable, class_of(portable)
        number = re.search(r"\d{4}", portable) if self._cls == CLASSES.index("ctb") else None
        self._vision.number = number.group() if number else None
        self._log("targets", fixed=fixed, portable=portable, place=self._place, cls=self._cls, number=self._vision.number)

    def ready(self, space):
        """行きの途中で、線まで行かずに撮影へ移ってよいか。space は行きの地図。

        移ると2眼はよそを向く。そこで、可搬対象を見つけ、1つ目の撮影位置まで、見えている空間の中を行けるとわかってからにする。
        """
        robot = self._robot
        p, v = robot.p, robot.v
        if self._place is None or p[1] > READY_Y or not self._sure():
            return False
        self.people = list(space.people.centers(robot.now).values())
        targets, things = self._targets()

        def straight(q):
            path = course(p, v, q)
            return ((np.linalg.norm(q - p, axis=1) < READY_REACH) & Paths(self._room, things, ASIDE).clear(path)
                    & is_clear(space, path, thing_margin(space, LEVELS[0])))
        self._first = plan(self._room, p, self._front(), targets, things, self._end(), v, straight)
        if self._first is None:
            return False
        self._log("ready", p=p, v=v, goal=self._first.p)
        return True

    def _sure(self):
        """可搬対象を確かに見つけたか。箱なら、番号も読めたか。知らない名前の物は待たない"""
        if self._cls is None:
            return True
        found = self._candidates(self._cls)
        return (bool(found) and found[0].votes[self._cls] >= READY_VOTES
                and (not self._vision.number or found[0].number >= READY_NUMBER))

    def run(self):
        """aim で決めた2つを撮り、帰り始める。知らない名前の物は撮らずに先へ進む。返り値は撮れた数"""
        done = 0
        if self._place is not None:
            done += self._take_fixed()
        if self._cls is not None:
            done += self._take_portable(self._portable, self._cls)
        self._head_home()
        return done

    # --- 撮る順番 ---

    def _targets(self):
        """撮る順の対象の [(位置, 距離の上限)] と、よける物"""
        targets = [(self._place, FIXED_REACH)]
        found = self._candidates(self._cls) if self._cls is not None else []
        things = self._things(found[0] if found else None)
        if found:                             # 可搬対象が見つかっていれば、その次の動きまで考えて位置を選ぶ
            targets.append((found[0].p, PORTABLE_REACH))
            things.append((found[0].p, self._cls))
        return targets, things

    def _take_fixed(self):
        robot, targets = self._robot, self._targets()[0]
        shot = Shot(self._fixed, self._place, robot.clock)
        stop, self._first = self._first or self._choose(shot), None
        self._log("plan", target=shot.name, p=stop.p, via=stop.via, seconds=stop.seconds,
                  portable=targets[1][0] if len(targets) > 1 else None, station=robot.station)
        self._shoot(shot, stop)
        return int(shot.reported > 0)

    def _choose(self, shot):
        """shot の撮影位置を、対象とよける物の、今の位置の見積もりから選ぶ"""
        robot, targets = self._robot, self._targets()[0] if shot.thing is None else [(shot.p, PORTABLE_REACH)]
        return plan(self._room, robot.p, self._front(), targets, self._around(shot), self._end(), robot.v)

    def _take_portable(self, name, cls):
        robot = self._robot
        tried, start, looks = [], robot.clock, 0
        # 違う箱だとわかった分は、回数に数えない。同じ箱は二度と候補にならないので、きりがある
        while robot.clock - start < PORTABLE_LIMIT and sum(not wrong for *_, wrong in tried) < 5:
            found = self._candidates(cls, tried)
            if not found:
                if looks == 8:
                    break
                if looks == 4:                # 1周見回しても見つからない。帰りの出発点へ移って、もう1周見回す
                    self._go_home()
                looks += 1
                self._log("look around", count=looks)
                self._look_around()
                continue
            thing = found[0]
            shot = Shot(name, thing.p, robot.clock, thing, cls, robot.station)
            self._shoot(shot, self._portable_stop(shot))
            if shot.reported:
                return 1
            tried.append((thing, robot.clock, shot.wrong))
        return 0

    def _portable_stop(self, shot):
        """可搬対象の撮影位置を選び、記録する"""
        robot, thing, stop = self._robot, shot.thing, self._choose(shot)
        self._log("plan", target=shot.name, p=stop.p, via=stop.via, seconds=stop.seconds, portable=shot.p,
                  age=robot.clock - thing.last, number=thing.number, station=robot.station)
        return stop

    def _candidates(self, cls, tried=()):
        """可搬対象らしい物を、確かな順に返す。あきらめた物も、そのあとで新しく見えたら、もう一度候補にする。

        近くの別の物と1つに覚えてしまうことがあるので、ほかの種類の票のほうが多くても、3割以上あれば候補にする。
        番号が違う箱は除く。そのそばに端だけが写った箱も、同じ箱を別の物として覚えたものなので除く。
        """
        things = list(self._vision.objects.things)
        others = [t for t in things if t.number < WRONG_NUMBER]

        def is_other(t):
            return t in others or not t.whole and any(np.linalg.norm(t.p - o.p) < SAME_BOX for o in others)

        def given_up(t):
            return any(t is u and (wrong or t.last <= when + 0.3) for u, when, wrong in tried)
        found = [t for t in things if t.votes[cls] > max(0.6, 0.3 * t.votes.max()) and t.p[1] < -7.2
                 and not given_up(t) and not is_other(t)]
        return sorted(found, key=lambda t: -t.number if self._vision.number else -t.votes[cls])

    def _things(self, but=None):
        """よける物。but は除く"""
        return ([(t.p, t.cls) for t in list(self._vision.objects.things) if t is not but and t.count >= 2]
                + [(p, ASTRONAUT) for p in self.people])

    def _around(self, shot):
        """shot を撮りに行くときに、よける物。撮る物も入れる"""
        return self._things(shot.thing) + [(shot.p, shot.cls)] if shot.thing is not None else self._targets()[1]

    def _end(self):
        return return_point(self._room, self._things()), HOME_FACE

    def _front(self):
        """今の正面の向き"""
        body = self._robot.body()
        return body[:3, 0] if body is not None else np.array([1.0, 0, 0])

    # --- 飛びながら撮る ---

    def _shoot(self, shot, stop):
        robot, aim, plans, looks = self._robot, shot.p, 1, 0
        points, better = [], None             # これから通る点と、引き直した撮影位置

        def moved():                          # 対象が、撮影位置を選んだときの見積もりと大きく違う所にあった
            return np.linalg.norm(shot.p - aim) > MOVED

        def done():
            nonlocal better
            if self._step(shot) or moved():
                return True
            better = self._reroute(shot, points)
            return better is not None

        while not shot.over and robot.clock - shot.started < SHOT_LIMIT:
            points, stop = [*stop.via, stop.p] if stop else [], None
            while points:
                robot.fly_to(points[0], done=done, passing=len(points) > 1, limit=40.0)
                if shot.over or moved():
                    break
                points, better = [*better.via, better.p] if better else points[1:], None
            points = []
            if moved():
                aim, plans = shot.p, plans + 1
                stop = self._portable_stop(shot) if plans <= 5 else None
                continue
            if self._hold(done, 1.5):
                continue
            r, angle = self._offset(shot.p)
            if shot.thing is not None and robot.clock - shot.seen > 4.0:
                if looks == 6:
                    break
                self._search(shot, looks)
                looks += 1
            elif angle <= REPORT_ANGLE and r > shot.near + 0.1:      # 写っているのに撮れないときは、近づく
                robot.fly_to(robot.p + min(0.2, r - shot.near) * unit(shot.p - robot.p), done=done, limit=20.0)
            elif angle <= REPORT_ANGLE:
                break
        if not shot.over:                     # それでもだめなら、そのまま報告してみる（失敗しても減点はない）
            for _ in range(3):
                self._try_report(shot)
                robot.wait(REPORT_EVERY)
        if np.isfinite(shot.seen):            # 直した位置を覚える。このあとの道で、よけるために使う
            shot.thing.p = shot.p.copy()
        r, angle = self._offset(shot.p)
        self._log("shot", target=shot.name, reported=shot.reported, tried=shot.tried, wrong=shot.wrong, number=shot.number,
                  p=shot.p, distance=r, angle=angle, seconds=robot.clock - shot.started, station=robot.station)

    def _reroute(self, shot, points):
        """points を順に通る道を、物の今の位置で見直す。近づきすぎるときは、選び直した撮影位置を返す。

        物は船内を流れるので、選んだ時に空いていた道でも、飛んでいるあいだにふさがる
        """
        robot = self._robot
        if not points or robot.clock - self._rechecked < RECHECK:
            return None
        self._rechecked = robot.clock
        p, v, paths = robot.p, robot.v, Paths(self._room, self._around(shot), ASIDE)

        def lack(points):
            *via, end = points
            path = around(p, v, via[0][None], end)[0] if via else course(p, v, end)[:, None]
            return float(paths.lack_along(path, end)[0])
        now = lack(points)
        if now <= CLOSER:
            return None
        stop = self._choose(shot)
        then = lack([*stop.via, stop.p])
        if then > now - CLOSER:               # 選び直しても、あまり離れない
            return None
        self._log("reroute", target=shot.name, p=stop.p, via=stop.via, before=now, after=then)
        return stop

    def _hold(self, done, sec):
        """その場で、done() が True になるまで待つ。sec 秒（実時間）たったら False"""
        end = time.time() + sec
        while time.time() < end:
            if done():
                return True
            self._robot.wait(0.01)
        return False

    def _step(self, shot):
        """1回分。対象を見て位置を直し、正面を向け、条件に入っていれば報告する。終わったら True"""
        if shot.thing is not None:            # 可搬対象は、船内を流れる
            station = self._robot.station
            shot.p, shot.station = carried(shot.p, shot.station, station), station
            self._see(shot)
            # 何度も違う番号に読めた箱と、条件に入っているのに続けて撮れない箱は、あきらめる。番号は2眼で読んだ分も合わせる
            if self._vision.number and shot.number + shot.thing.number - 0.3 * shot.failed < WRONG_NUMBER:
                shot.wrong = True
        if shot.over:
            return True
        if not self._searching:
            self._robot.face(main_facing(shot.p - self._robot.p))
        r, angle = self._offset(shot.p)
        if r <= REPORT_RANGE and angle <= REPORT_ANGLE and (shot.thing is None or np.isfinite(shot.seen)):
            self._try_report(shot)
        return shot.over

    def _try_report(self, shot):
        if time.time() < self._next_report:
            return
        self._next_report = time.time() + REPORT_EVERY
        ok = self._report(shot.name)
        if ok is None:                        # サービスがまだない
            return
        shot.tried += 1
        shot.reported += bool(ok)
        if ok:
            shot.failed = shot.missed = 0
            return
        r, angle = self._offset(shot.p)
        shot.failed += r < SURE_RANGE and angle < SURE_ANGLE
        shot.missed += angle < SURE_ANGLE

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
        if not self._searching and (np.linalg.norm(d) > 2.5 or degrees_between(d, body[:3, 0]) > 75):
            return                                                    # まだ画面に入らない
        camera = body @ MAIN_CAMERA
        toward, best = shot.p - camera[:3, 3], None
        for found in self._vision.find(rgb):
            if found.cls != shot.cls:
                continue
            r = locate(found, None, camera)[0] - camera[:3, 3]
            far = np.linalg.norm(r)
            if found.cut:                     # 見えている部分の中ほどは、物の中心ではない。見積もりと食い違う分だけ直す
                x, y, z = toward @ camera[:3, :3]
                u, v = found.nearest_center((SIZE / 2 - FOCAL * y / max(x, 1e-6), SIZE / 2 - FOCAL * z / max(x, 1e-6)))
                r = far * unit(camera[:3, :3] @ [FOCAL, SIZE / 2 - u, SIZE / 2 - v])
            angle = degrees_between(r, toward)
            if angle > 35 and self._is_another(camera[:3, 3] + r, shot):
                continue
            number = self._vision.read(rgb, found.box)
            key = angle + 90 * (number < -0.3)
            if best is None or key < best[0]:
                best = key, angle, far, r / far, number, found.cut
        if best is None:
            return
        _, angle, far, r, number, cut = best
        shot.number += number
        # 距離は覚えていた値を使う。向きが大きくずれたときと、見かけの大きさ（端で切れていると、実際より遠く見える）
        # からありえないときだけ替える。報告が続けて失敗したら、覚えていた値を疑って、範囲を狭める。缶は小さく、遠くから測った
        # 距離が手前にずれることがあるので、報告の条件ぎりぎりの失敗でも疑う
        known = np.linalg.norm(toward)
        doubtful = shot.failed >= 2 or CLASSES[shot.cls] == "coke" and shot.missed >= 2
        least = 0.0 if cut else 0.85 if doubtful else 0.55
        if angle > 35 or not least * far < known < 1.35 * far:
            known, shot.failed, shot.missed = far, 0, 0
        shot.p = camera[:3, 3] + r * max(0.3, known)
        shot.seen = stamp

    def _is_another(self, p, shot):
        """点 p に見えた物が、同じ種類の別の物に近いか"""
        return any(np.linalg.norm(p - t.p) < np.linalg.norm(p - shot.p) for t in list(self._vision.objects.things)
                   if t is not shot.thing and t.cls == shot.cls and t.votes[t.cls] > 1.0)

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
        """2眼カメラを 90 度回す。部屋の下や上の端にいるときは、反対の端まで写るように傾ける"""
        body = self._robot.body()
        f = unit(np.cross([0, 0, 1.0], (body[:3, 1] if body is not None else BACK) * [1, 1, 0]))
        f[2] = (MIDDLE - self._robot.p[2]) / 1.2
        self._robot.fly_to(self._robot.p, stereo_facing(unit(f)), limit=20.0)
        self._robot.wait(1.0)

    def _head_home(self):
        """帰り始める。地図の範囲にいれば、その場から次へ渡す。奥にいれば、範囲に入る所へまっすぐ向かう。

        出発点に寄ると、後ろ向きの速さがついたり、点をはさんで止まりかけたりして、帰りの始めに数秒遅れる
        """
        robot, home = self._robot, stereo_facing(BACK)
        robot.face(home)
        if robot.p[1] > MAP_Y:
            self._log("home", end=robot.p, via=[])
            return
        end = Paths(self._room, self._things()).way_out(robot.p, robot.v, MAP_Y, START_Y)
        if end is None:                       # まっすぐ出られない
            self._go_home()
            return
        self._log("home", end=end, via=[])
        robot.fly_to(end, home, done=self._on_the_map, limit=40.0)

    def _on_the_map(self):
        """帰りの地図の範囲に入り、2眼が帰りの向きを見ているか"""
        body = self._robot.body()
        return self._robot.p[1] > MAP_Y and body is not None and degrees_between(body[:3, 1], BACK) < 20

    def _go_home(self):
        """帰りの出発点へ向かう。2眼が帰りの向きを見て、地図の範囲に入ったら、止まらずに次へ渡す"""
        robot, things = self._robot, self._things()
        end, home = return_point(self._room, things), stereo_facing(BACK)
        via = Paths(self._room, things).via(robot.p, end, robot.v)
        self._log("home", end=end, via=via)
        for p in via:
            robot.fly_to(p, home, passing=True, limit=40.0)
        robot.fly_to(end, home, done=self._on_the_map, limit=40.0)
