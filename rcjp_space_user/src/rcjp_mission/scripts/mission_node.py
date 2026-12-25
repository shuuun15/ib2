#!/usr/bin/env python3
"""GSE の User Logic を受けて、競技の手順を実行するノード。

GSE（platform_manager）との取り決め:
  /ib2_user/start    開始（id=1 で競技の全部の手順）
  /ib2_user/stop     停止
  /ib2_user/status   今の状態を1秒ごとに送る
  /ib2_user/complete 終わったことを知らせる
"""
import threading
import time

import rospy
from platform_msgs.msg import UserLogic, UserNodeStatus
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from score_manager.srv import CaptureReport
from std_msgs.msg import Time
from std_srvs.srv import Trigger

from rcjp_mission.mission import Mission, MissionError
from rcjp_mission.photo import Photographer
from rcjp_mission.record import Record
from rcjp_mission.robot import Robot, RobotError, Stopped
from rcjp_mission.vision import Cameras, Vision

FULL_MISSION = 1
STATUS_SIZE = 800
# 採点側は、点検エリアに入ってから報告を受け付けるまでに、実時間で 2〜3 秒かかる。その間の報告は
# 「成功」と返っても加点されないので、サービスが現れてからこの秒数だけ待つ
REPORT_DELAY = 4.0


class Reporter:
    """撮影の報告（/report_capture）"""

    def __init__(self):
        self._call = rospy.ServiceProxy("/report_capture", CaptureReport)
        self._ready = None

    def start(self):
        """競技を始めたら呼ぶ。サービスが現れるのを裏で待つ"""
        self._ready = None
        threading.Thread(target=self._watch, daemon=True).start()

    def _watch(self):
        try:
            rospy.wait_for_service("/report_capture")
            self._ready = time.time() + REPORT_DELAY
        except rospy.ROSException:
            pass

    def __call__(self, name):
        """成功したかを返す。まだ報告を受け付けないときは None"""
        if self._ready is None or time.time() < self._ready:
            return None
        try:
            response = self._call(name)
        except rospy.ServiceException as e:
            rospy.logwarn("/report_capture: %s", e)
            return None
        rospy.loginfo("/report_capture %s: %s", name, response.message)
        return response.success


class MissionNode:
    def __init__(self):
        self._status = "loading"
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.Lock()
        self._robot = Robot(self._stop.is_set)
        self._robot.vision = Vision(Cameras(), self._robot.body)
        self._robot.vision.warm_up()
        self._reporter = Reporter()
        self._start_service = rospy.ServiceProxy("/competition_start", Trigger)
        self._status_pub = rospy.Publisher("/ib2_user/status", UserNodeStatus, queue_size=1)
        self._complete_pub = rospy.Publisher("/ib2_user/complete", Time, queue_size=1)
        rospy.Service("/ib2_user/stop", StopProcessingUserNode, self._on_stop)
        rospy.Subscriber("/ib2_user/start", UserLogic, self._on_start)
        self._report("ready")

    def _on_start(self, msg):
        with self._lock:
            if self._thread and self._thread.is_alive():
                rospy.logwarn("実行中のため、User Logic %d を無視した", msg.id)
                return
            if msg.id != FULL_MISSION:
                self._report("unknown user logic: {}".format(msg.id))
                self._complete_pub.publish(Time(data=rospy.Time.now()))
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def _on_stop(self, _request):
        self._stop.set()
        if self._thread:
            self._thread.join()
        return StopProcessingUserNodeResponse(result=StopProcessingUserNodeResponse.SUCCESS)

    def _run(self):
        record = Record("~/.ros/rcjp_log", lambda: self._robot.clock)
        rospy.loginfo("記録: %s", record.path)
        vision = self._robot.vision
        mission = Mission(self._robot, vision, Photographer(self._robot, vision, self._reporter, record),
                          self._start_competition, self._report, record)
        try:
            mission.run()
            self._report("complete")
        except Stopped:
            self._report("stopped")
            self._robot.give()
            return  # 停止は GSE から頼まれたものなので、完了は知らせない
        except (MissionError, RobotError) as e:
            rospy.logerr("中止: %s", e)
            self._report("failed: {}".format(e))
            self._robot.give()
        except Exception:  # スレッドの中で消えると、GSE からは実行中に見え続けるため
            rospy.logerr("想定外のエラー", exc_info=True)
            self._report("failed: unexpected error")
            self._robot.give()
        self._complete_pub.publish(Time(data=rospy.Time.now()))

    def _start_competition(self):
        try:
            self._start_service.wait_for_service(1.0)
            response = self._start_service()
        except (rospy.ROSException, rospy.ServiceException) as e:
            return False, str(e)
        if response.success:
            self._reporter.start()
        return response.success, response.message

    def _report(self, text):
        self._status = text
        rospy.loginfo("[mission] %s", text)

    def spin(self):
        while not rospy.is_shutdown():
            data = self._status.encode("utf-8")[:STATUS_SIZE]
            # int8[800] なので、UTF-8 の 0x80 以上のバイトは負の値にする
            signed = [b - 256 if b > 127 else b for b in data] + [0] * (STATUS_SIZE - len(data))
            self._status_pub.publish(UserNodeStatus(stamp=rospy.Time.now(), msg=signed))
            time.sleep(1.0)


if __name__ == "__main__":
    rospy.init_node("rcjp_mission")
    MissionNode().spin()
