#!/usr/bin/env python3
"""時刻（/clock）と TF（/tf）を束ねて、本体に渡すノード。

シミュレータは、シミュレーション時刻の1秒に、時刻を約 1000 回、TF を約 1400 回送る。本体が直接受け取ると、受信だけで
Python の処理が詰まり、画像と経路の計算が遅れる。別のプログラムで受け取り、PERIOD ごとに1通にまとめて渡す。

TF のうち渡すのは、本体が使う MOVING の frame だけ。シミュレータは、同じ時刻の TF を約 10 回続けて送る。tf2 は最初の値だけを使い、
残りは1つずつ警告を出して捨てるので、ここで先に捨てる。時刻の違う TF は1つも捨てない。
"""
import threading

import rospy
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

from rcjp_mission.robot import MOVING

PERIOD = 0.01                           # 渡す間隔（シミュレーション時刻）[s]


class Relay:
    def __init__(self):
        self._lock, self._waiting, self._sent = threading.Lock(), [], None
        self._stamps = {}                                    # frame ごとの、最後に受け取った時刻
        self._clock = rospy.Publisher("/rcjp/clock", Clock, queue_size=1, tcp_nodelay=True)
        self._tf = rospy.Publisher("/rcjp/tf", TFMessage, queue_size=100, tcp_nodelay=True)
        rospy.Subscriber("/tf", TFMessage, self._on_tf)
        rospy.Subscriber("/clock", Clock, self._on_clock, queue_size=1, tcp_nodelay=True)

    def _on_tf(self, m):
        with self._lock:
            for t in m.transforms:
                name, stamp = t.child_frame_id, t.header.stamp
                if name in MOVING and self._stamps.get(name) != stamp:
                    self._stamps[name] = stamp
                    self._waiting.append(t)

    def _on_clock(self, m):
        now = m.clock.to_sec()
        if self._sent is not None and 0 <= now - self._sent < PERIOD:
            return
        self._sent = now
        with self._lock:
            waiting, self._waiting = self._waiting, []
        if waiting:
            self._tf.publish(TFMessage(waiting))
        self._clock.publish(m)


if __name__ == "__main__":
    rospy.init_node("rcjp_relay", disable_rostime=True)      # 自分の時計は要らないので、/clock を二重に受け取らない
    Relay()
    rospy.spin()
