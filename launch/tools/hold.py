# 起動してから競技プログラムが動き出すまで、機体をドックの前（25 cm）に留める。start.sh がシミュレータのコンテナの中で動かす
# 何もしないと航法も制御も止まったままで、機体は漂って壁に触れる。競技プログラム（ほかのノード）が航法か制御に指令を出したら、任せて終わる
# 航法の値は、きぼうのモデルが動く分を含まない。採点と同じ TF で船内の位置を見て、ずれたら目標を直す
import time
import numpy as np, rospy, tf2_ros
from actionlib import SimpleActionClient
from actionlib_msgs.msg import GoalStatus
from ib2_msgs.msg import (CtlCommandAction, CtlCommandActionGoal, CtlCommandGoal, CtlStatusType, Navigation, NavigationStartUpAction,
                          NavigationStartUpActionGoal, NavigationStartUpGoal, NavigationStartUpResult)

FRONT = np.array([0.25, 0, 0])      # 留める位置（dock_body）。競技プログラムの始まりの位置と同じ
NEAR = 0.02                         # これよりずれたら、目標を直す [m]
xyz = lambda v: np.array([v.x, v.y, v.z])
taken, nav = [], [None]


def others(m):
    who = m._connection_header.get("callerid")
    if who != rospy.get_name() and not taken:
        taken.append(who)


def dock_position(buf):
    try:
        return xyz(buf.lookup_transform("dock_body", "body", rospy.Time(0)).transform.translation)
    except tf2_ros.TransformException:
        return None


rospy.init_node("rcjp_hold")
buf = tf2_ros.Buffer(); listener = tf2_ros.TransformListener(buf)
rospy.Subscriber("/sensor_fusion/navigation", Navigation, lambda m: nav.__setitem__(0, m), queue_size=1)
rospy.Subscriber("/sensor_fusion/navigation_start_up/goal", NavigationStartUpActionGoal, others)
rospy.Subscriber("/ctl/command/goal", CtlCommandActionGoal, others)
start_up, ctl = SimpleActionClient("/sensor_fusion/navigation_start_up", NavigationStartUpAction), SimpleActionClient("/ctl/command", CtlCommandAction)
if not (start_up.wait_for_server(rospy.Duration(20)) and ctl.wait_for_server(rospy.Duration(20))):
    raise SystemExit("NG: 航法か制御が見つからない")
start_up.send_goal_and_wait(NavigationStartUpGoal(command=NavigationStartUpGoal.ON), rospy.Duration(20))
result = start_up.get_result()
if result is None or result.type != NavigationStartUpResult.ON_READY:
    raise SystemExit("NG: 航法を入れられない: %s" % result)
print("航法を入れた", flush=True)
held = False
while not rospy.is_shutdown() and not taken:
    p, m = dock_position(buf), nav[0]
    if p is not None and m is not None and ctl.get_state() not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
        if np.linalg.norm(p - FRONT) > NEAR:
            goal = CtlCommandGoal()
            goal.type.type = CtlStatusType.MOVE_TO_ABSOLUTE_TARGET
            goal.target.header.stamp = rospy.Time.now()
            t = goal.target.pose
            t.position.x, t.position.y, t.position.z = FRONT + xyz(m.pose.pose.position) - p
            t.orientation.w = 1 - 1e-9          # 制御側は 2*acos(w) を計算する。1 を超えると止まるので、わずかに縮める
            ctl.send_goal(goal)
        elif not held:
            held = True
            print("ドックの前に留めた（%.1f 秒）" % rospy.get_time(), flush=True)
    time.sleep(0.5)
if taken:
    print("%s に任せて終わる（%.1f 秒）" % (taken[0], rospy.get_time()), flush=True)
