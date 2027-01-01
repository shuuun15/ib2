#!/usr/bin/python3
"""起動の窓を前面に出す（あとから開いた Gazebo の全画面ウィンドウの背面に隠れるため）。使い方: raise_terminator.py <窓の設定ファイル>

前に出すのは、その設定ファイルで開いた terminator の窓だけ。普段使いの端末の窓には触らない。
"""
import sys
import time
import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Wnck", "3.0")
from gi.repository import Gtk, Wnck



def ours(pid):
    try:
        with open("/proc/%d/cmdline" % pid, "rb") as f:
            return sys.argv[1].encode() in f.read().split(b"\0")
    except OSError:
        return False


screen = Wnck.Screen.get_default()
screen.force_update()
targets = [w for w in screen.get_windows()
           if (w.get_class_group_name() or "").lower() == "terminator"
           and w.get_window_type() == Wnck.WindowType.NORMAL and ours(w.get_pid())]
for w in targets:
    w.activate(int(time.time()))
print("raised" if targets else "起動の窓が見つからない", len(targets))
