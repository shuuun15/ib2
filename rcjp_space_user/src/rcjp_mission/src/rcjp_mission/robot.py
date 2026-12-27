"""本物の機体。航法（/sensor_fusion）、標準の制御（/ctl/command）、自前の制御（/ctl/wrench）をまとめる。

シミュレータでは、きぼうのモデルが時間とともに動く（数分で数十 cm）。/sensor_fusion/navigation は
この動きを含まないため、壁やドックに対する位置とずれていく。採点と同じ TF を本当の位置とみなし、
航法の値とのずれを直しながら飛ぶ。

撮影対象や宇宙飛行士は宇宙空間に浮いているので、きぼうが動くと船内を流れて見える。その分は、宇宙空間での
きぼうの姿勢（station）から求める。航法と TF のずれからは求められない（きぼうの回転の分が入らない）。
"""
import threading
import time

import numpy as np
import rospy
import tf2_ros
from actionlib import SimpleActionClient
from geometry_msgs.msg import PoseStamped, Quaternion, WrenchStamped
from ib2_msgs.msg import (
    CtlCommandAction,
    CtlCommandGoal,
    CtlStatusType,
    Navigation,
    NavigationStartUpAction,
    NavigationStartUpGoal,
    NavigationStartUpResult,
)
from std_msgs.msg import Bool

from rcjp_mission.control import (
    angle_between,
    dock_to_iss,
    iss_to_dock,
    matrix,
    PASSING,
    Pilot,
    pose,
    stereo_facing,
    toward,
    turn_frame,
)

OWN_CONTROL = "/rcjp/own_control"       # 自前の制御を使っているあいだ True。見張り（guard_node.py）が読む
SERVER_TIMEOUT = 20.0
BUMP = 0.15                             # 目標からこれよりずれたら、何かに触れたとみなす [m]
SILENCE = 0.5                           # 航法か力の指令がこれだけ途切れたら、止まったとみなす [s]
FRAME_LIMIT = np.array([12.0, 3.0, 3.0])      # dock_body での位置が、これより外なら誤った値とみなす [m]
MOVING = ("body", "iss_body")           # 動くのに、/tf_static にも入っている frame


class RobotError(Exception):
    """機体を動かせない。"""


class Stopped(Exception):
    """停止を頼まれた。"""


def xyz(v):
    return np.array([v.x, v.y, v.z])


def quat(q):
    return np.array([q.x, q.y, q.z, q.w])


def wrench_message(stamp, force, torque):
    m = WrenchStamped()
    m.header.stamp, m.header.frame_id = stamp, "body"
    m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = force
    m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z = torque
    return m


class Listener(tf2_ros.TransformListener):
    """TF を受け取る。動く frame の固定の値が先に届くと、tf2 は時刻の指定を無視して、いつも最新の値を返す。それを防ぐため、捨てる"""

    def static_callback(self, data):
        data.transforms = [t for t in data.transforms if t.child_frame_id not in MOVING]
        super().static_callback(data)


def ctl_goal(kind, p=(0, 0, 0), q=(0, 0, 0, 1.0)):
    goal = CtlCommandGoal(target=PoseStamped())
    goal.type.type = kind
    goal.target.header.stamp = rospy.Time.now()
    goal.target.pose.position.x, goal.target.pose.position.y, goal.target.pose.position.z = p
    # 制御側は 2*acos(w) で回転量を求める。w が丸め誤差で 1 を超えると止まってしまうので、わずかに縮めておく
    goal.target.pose.orientation = Quaternion(*(np.asarray(q, float) * (1 - 1e-9)))
    return goal


class Robot:
    """位置と速度は iss_body、向きは dock_body の四元数で受け渡しする。"""

    def __init__(self, stopped=lambda: False):
        self._stopped = stopped
        self._pilot, self._lock = Pilot(), threading.RLock()
        self._own, self._policy, self._count = False, None, 0
        self._nav, self._offset = None, np.zeros(3)
        self._station = None
        self._start, self._cycle_end, self._seen = 0.0, 0.0, None
        self._restarted = -np.inf                            # 航法を入れ直した時刻
        self.vision = None
        self.bumps = 0                                       # 目標から大きくずれた回数
        self._tf = tf2_ros.Buffer(rospy.Duration(20))
        self._tf_listener = Listener(self._tf)
        self._wrench = rospy.Publisher("/ctl/wrench", WrenchStamped, queue_size=1)
        self._own_pub = rospy.Publisher(OWN_CONTROL, Bool, queue_size=1, latch=True)
        self._start_up = SimpleActionClient("/sensor_fusion/navigation_start_up", NavigationStartUpAction)
        self._ctl = SimpleActionClient("/ctl/command", CtlCommandAction)
        rospy.Subscriber("/sensor_fusion/navigation", Navigation, self._on_navigation, queue_size=1, tcp_nodelay=True)
        for check in (self._check_position, self._check_navigation):
            threading.Thread(target=self._repeat, args=(check,), daemon=True).start()

    # --- 位置 ---

    def dock_pose(self, stamp=None, timeout=0.3):
        """機体の位置と向き（dock_body）。stamp（秒）を渡すと、その時刻の値。わからなければ None"""
        at = rospy.Time.from_sec(stamp) if stamp is not None else rospy.Time(0)
        try:
            t = self._tf.lookup_transform("dock_body", "body", at, rospy.Duration(timeout)).transform
        except tf2_ros.TransformException:
            return None
        p = xyz(t.translation)
        return (p, quat(t.rotation)) if np.all(abs(p) < FRAME_LIMIT) else None

    def body(self, stamp=None):
        """機体の姿勢（iss_body、4x4）。stamp（秒）を渡すと、その時刻の値。わからなければ None"""
        x = self.dock_pose(stamp)
        return pose(*x) if x else None

    @property
    def station(self):
        """宇宙空間でのきぼうの姿勢（4x4）。まだわからなければ None。geometry.carried に渡して、漂っている物を動かす"""
        try:
            t = self._tf.lookup_transform("base", "iss_body", rospy.Time(0)).transform
        except tf2_ros.TransformException:
            return self._station
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = matrix(quat(t.rotation)), xyz(t.translation)
        self._station = m
        return m

    @property
    def clock(self):
        """シミュレーションの時刻 [s]。画像の時刻と同じ"""
        return rospy.Time.now().to_sec()

    @property
    def now(self):
        """競技を始めてからの時刻 [s]"""
        return self.clock - self._start

    def start_clock(self):
        self._start = self.clock

    @property
    def p(self):
        with self._lock:
            return dock_to_iss(self._pilot.p)

    @property
    def v(self):
        with self._lock:
            return turn_frame(self._pilot.v)

    # --- 制御 ---

    def _on_navigation(self, m):
        self._nav = m
        self._count += 1
        if self._own and self._count % 4 == 0:               # 200 Hz のうち4回に1回（50 Hz）
            with self._lock:
                if self._own:
                    self._control(m)

    def _control(self, m):
        pilot = self._pilot
        if self._policy and self._count % 20 == 0:           # 10 Hz
            v = self._policy(dock_to_iss(pilot.p), turn_frame(pilot.v))
            pilot.command(turn_frame(v))
        force, torque = pilot.update(m.pose.header.stamp.to_sec(), xyz(m.pose.pose.position) - self._offset,
                                     xyz(m.twist.linear), quat(m.pose.pose.orientation), xyz(m.twist.angular))
        self._wrench.publish(wrench_message(m.pose.header.stamp, force, torque))

    @staticmethod
    def _repeat(check):
        while not rospy.is_shutdown():
            rospy.sleep(0.1)
            check()

    def _check_position(self):
        """航法の値と TF のずれを少し直す。目標から大きくずれていたら、今の位置から飛び直す。毎秒 10 回呼ぶ"""
        self._correct(0.3)
        x = self.dock_pose(timeout=0.05) if self._own else None
        with self._lock:
            if x is None or not self._own:
                return
            error = np.linalg.norm(x[0] - self._pilot.p)
            if error > BUMP:
                self.bumps += 1
                rospy.logwarn("目標から %.2f m ずれた（%d 回目）。今の位置から飛び直す", error, self.bumps)
                q, v = self._pilot.q_cmd, self._pilot.v_cmd
                self._pilot.reset(x[0], x[1], xyz(self._nav.twist.linear))
                self._pilot.q_cmd, self._pilot.v_cmd = q, v

    def _check_navigation(self):
        """航法が途切れたら、ファンを止め、航法を切って入れ直す。毎秒 10 回呼ぶ。

        シミュレータの航法は、まれに何も知らせずに止まり、入れ直すまで戻らない。そのあいだ力を計算できず、
        ファンは最後の指令のまま回り続ける。
        """
        now = self.clock
        silent = now - self._nav.pose.header.stamp.to_sec() if self._own else 0.0
        if silent < SILENCE or now - self._restarted < 3.0:
            return
        self._restarted = now
        rospy.logwarn("航法が %.1f 秒途切れた。入れ直す", silent)
        self._wrench.publish(wrench_message(rospy.Time.now(), np.zeros(3), np.zeros(3)))
        # 続けて送ると、OFF を始める前に ON で上書きされることがある。OFF が済むのを待ってから ON を送る
        off = NavigationStartUpGoal(command=NavigationStartUpGoal.OFF)
        self._start_up.send_goal_and_wait(off, rospy.Duration(3), rospy.Duration(1))
        self._start_up.send_goal(NavigationStartUpGoal(command=NavigationStartUpGoal.ON))

    def _correct(self, k):
        m = self._nav
        x = self.dock_pose(m.pose.header.stamp.to_sec(), 0.1) if m else None
        if x:
            self._offset = self._offset + k * (xyz(m.pose.pose.position) - x[0] - self._offset)

    def navigation_on(self):
        for client, name in ((self._start_up, "navigation_start_up"), (self._ctl, "/ctl/command")):
            if not client.wait_for_server(rospy.Duration(SERVER_TIMEOUT)):
                raise RobotError("{} が見つからない".format(name))
        self._start_up.send_goal_and_wait(NavigationStartUpGoal(command=NavigationStartUpGoal.ON))
        result = self._start_up.get_result()
        if result is None or result.type != NavigationStartUpResult.ON_READY:
            raise RobotError("Navigation を ON にできない: {}".format(result))
        end = time.time() + SERVER_TIMEOUT
        while self._nav is None or self.dock_pose() is None:
            if time.time() > end:
                raise RobotError("/sensor_fusion/navigation か TF が届かない")
            self._check_stop()
            time.sleep(0.05)
        self._correct(1.0)

    def take(self):
        """標準の制御を待機にして、自前の制御に切りかえる。"""
        self._ctl.send_goal_and_wait(ctl_goal(CtlStatusType.STAND_BY), rospy.Duration(5))
        self._correct(1.0)
        x = self.dock_pose()
        if x is None:
            raise RobotError("TF（dock_body → body）を引けない")
        with self._lock:
            self._pilot.reset(x[0], x[1], xyz(self._nav.twist.linear))
            self._policy, self._own = None, True
        self._own_pub.publish(True)

    def give(self):
        """止まってから、標準の制御に戻す。"""
        if not self._own:
            return
        with self._lock:
            self._policy = None
            self._pilot.command(np.zeros(3))
        end = self.now + 20.0
        while np.linalg.norm(self.v) > 0.005 and self.now < end and not rospy.is_shutdown():
            time.sleep(0.02)
        with self._lock:
            self._own = False
        self._ctl.send_goal_and_wait(ctl_goal(CtlStatusType.KEEP_POSE), rospy.Duration(5))
        self._own_pub.publish(False)

    # --- 飛ぶ ---

    def _check_stop(self):
        if self._stopped() or rospy.is_shutdown():
            raise Stopped()

    def face(self, q):
        """向き q（dock_body の四元数）へ回り始める。待たない"""
        with self._lock:
            self._pilot.q_cmd = np.asarray(q, float)

    def follow(self, policy, sec):
        """policy(位置, 速度) が返す速度で飛ぶ。前の周期の終わりから sec 秒たつまで待つ（計算の時間も周期に含める）。

        戻ったあとも、次の follow までは同じ policy で飛び続ける。
        """
        with self._lock:
            self._policy = policy
        now = self.now
        self._cycle_end = max(min(self._cycle_end + sec, now + sec), now + 0.1)
        while self.now < self._cycle_end:
            self._check_stop()
            time.sleep(0.005)

    def look(self, f):
        """2眼カメラを向き f（iss_body）へ向け始め、いちばん新しい View を返す。1秒待っても新しい画像がなければ None"""
        self.face(stereo_facing(f))
        end = self.now + 1.0
        while self.now < end:
            view = self.vision.view
            if view is not None and view.stamp != self._seen:
                self._seen = view.stamp
                return view.restamped(view.stamp - self._start)
            self._check_stop()
            time.sleep(0.005)
        return None

    def fly_to(self, p, q=None, done=lambda: False, passing=False, limit=60.0):
        """p（iss_body）へまっすぐ飛び、向き q（dock_body の四元数）へ回る。

        着くか、done() が True になったら戻る。passing なら、止まらずに PASSING まで近づいた所で着いたとみなす。
        着いたか done() なら True、limit 秒たったら False
        """
        p = np.asarray(p, float)
        with self._lock:
            self._policy = toward(p)
            if q is not None:
                self._pilot.q_cmd = np.asarray(q, float)
        end = self.now + limit
        while self.now < end:
            self._check_stop()
            if done():
                return True
            left = np.linalg.norm(self.p - p)
            with self._lock:
                turned = angle_between(self._pilot.q, self._pilot.q_cmd) < 0.03
            if left < PASSING if passing else turned and left < 0.03 and np.linalg.norm(self.v) < 0.02:
                return True
            time.sleep(0.01)
        return False

    def wait(self, sec):
        """実時間で待つ。前の目標へは飛び続ける"""
        end = time.time() + sec
        while time.time() < end:
            self._check_stop()
            time.sleep(min(0.02, sec))

    def go(self, p, q, limit=60.0):
        """標準の命令で p（iss_body）へ動く。着いたときのずれ [m] を返す"""
        self._correct(1.0)
        self._ctl.send_goal(ctl_goal(CtlStatusType.MOVE_TO_ABSOLUTE_TARGET, iss_to_dock(p) + self._offset, q))
        end = self.now + limit
        while not self._ctl.wait_for_result(rospy.Duration(0.2)):
            if self._stopped() or rospy.is_shutdown() or self.now > end:
                self._ctl.cancel_all_goals()
                self._check_stop()
                break
        x = self.dock_pose()
        return float(np.linalg.norm(dock_to_iss(x[0]) - p)) if x else np.inf
