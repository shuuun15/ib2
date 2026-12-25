#!/usr/bin/env python3
"""見張り。自前の制御のあいだに力の指令が途切れたら、機体を減速させて止め、標準の制御に戻す。

力の指令が途切れても、ファンは最後の指令のまま回り続ける。本体のプログラムが落ちたときに機体が動き続けないよう、
別のプログラムとして動かす。
"""
import threading

import numpy as np
import rospy
from actionlib import SimpleActionClient
from geometry_msgs.msg import WrenchStamped
from ib2_msgs.msg import CtlCommandAction, CtlStatusType, Navigation
from std_msgs.msg import Bool

from rcjp_mission.pilot import Pilot
from rcjp_mission.robot import OWN_CONTROL, ctl_goal, quat, wrench_message, xyz

SILENCE = 0.5                 # 力の指令がこれだけ途切れたら、代わりに止める [s]


class Guard:
    def __init__(self):
        self._watching, self._braking, self._last, self._count = False, False, None, 0
        self._pilot, self._lock = Pilot(), threading.Lock()
        self._ctl = SimpleActionClient("/ctl/command", CtlCommandAction)
        self._pub = rospy.Publisher("/ctl/wrench", WrenchStamped, queue_size=1)
        rospy.Subscriber(OWN_CONTROL, Bool, self._on_own)
        rospy.Subscriber("/ctl/wrench", WrenchStamped, self._on_wrench, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("/sensor_fusion/navigation", Navigation, self._on_navigation, queue_size=1, tcp_nodelay=True)

    def _on_own(self, m):
        with self._lock:
            self._watching, self._braking, self._last = m.data, False, None

    def _on_wrench(self, m):
        if m._connection_header.get("callerid") != rospy.get_name():
            self._last = m.header.stamp

    def _on_navigation(self, m):
        self._count += 1
        if not self._watching or self._count % 4:
            return
        with self._lock:
            stamp = m.pose.header.stamp
            self._last = self._last or stamp
            state = xyz(m.pose.pose.position), xyz(m.twist.linear), quat(m.pose.pose.orientation), xyz(m.twist.angular)
            if not self._braking:
                if (stamp - self._last).to_sec() < SILENCE:
                    return
                rospy.logwarn("力の指令が %.1f 秒途切れた。見張りが機体を止める", (stamp - self._last).to_sec())
                self._pilot.reset(state[0], state[2], state[1])
                self._braking = True
            self._pub.publish(wrench_message(stamp, *self._pilot.update(stamp.to_sec(), *state)))
            if np.linalg.norm(self._pilot.v) < 1e-6 and np.linalg.norm(state[1]) < 0.01:
                self._watching = self._braking = False
                threading.Thread(target=self._hand_over, daemon=True).start()

    def _hand_over(self):
        self._ctl.wait_for_server(rospy.Duration(20))
        self._ctl.send_goal_and_wait(ctl_goal(CtlStatusType.KEEP_POSE), rospy.Duration(5))
        rospy.logwarn("見張りが機体を止め、標準の制御に戻した")


if __name__ == "__main__":
    rospy.init_node("rcjp_guard")
    Guard()
    rospy.spin()
