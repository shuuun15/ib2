#!/usr/bin/python3
"""terminator の窓を前面に出す（あとから開いた Gazebo の全画面ウィンドウの背面に隠れるため）。"""
import time
import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Wnck", "3.0")
from gi.repository import Gtk, Wnck

screen = Wnck.Screen.get_default()
screen.force_update()
targets = [w for w in screen.get_windows()
           if (w.get_class_group_name() or "").lower() == "terminator"
           and w.get_window_type() == Wnck.WindowType.NORMAL]
for w in targets:
    w.activate(int(time.time()))
print("raised" if targets else "terminator の窓が見つからない", len(targets))
