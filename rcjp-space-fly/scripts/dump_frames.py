#!/usr/bin/env python3
"""rec.bag の画像を、時刻の範囲と間隔を決めて JPEG にする。rosbag があるイメージの中で動かす。
使い方: dump_frames.py <rec.bag> <出力> <main|left|right> <始め[s]> <終わり[s]> [間隔[s]=1.0]（時刻はシミュレーションの秒）"""
import os
import sys

import cv2
import numpy as np
import rosbag
import rospy

bag, out, name, start, end = sys.argv[1:6]
step, last, count = float(sys.argv[6]) if len(sys.argv) > 6 else 1.0, -1e9, 0
os.makedirs(out, exist_ok=True)
for _, m, _ in rosbag.Bag(bag).read_messages(["/camera_%s/image_raw" % name], rospy.Time.from_sec(float(start)),
                                             rospy.Time.from_sec(float(end))):
    stamp = m.header.stamp.to_sec()
    if stamp - last < step - 1e-3:
        continue
    last = stamp
    image = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
    cv2.imwrite("%s/%s_%07.2f.jpg" % (out, name, stamp), image[:, :, ::-1] if m.encoding.startswith("rgb") else image)
    count += 1
print(name, count, "枚")
