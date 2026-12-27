#!/bin/bash
# 提出用イメージの入口。GSE（platform_manager）が ROS_MASTER_URI を渡して起動する。
source /catkin_ws/devel/setup.bash
export ROS_IP="$(hostname -I | cut -d ' ' -f1)"

# 補正に失敗しても、プログラムの起動は続ける
python3 /usr/local/bin/fix_ros_hosts.py || echo "[cmd.sh] ホスト名の補正に失敗した。そのまま続ける"

echo "[cmd.sh] ROS_MASTER_URI=$ROS_MASTER_URI ROS_IP=$ROS_IP"
echo "[cmd.sh] roslaunch $USER_PACKAGE $USER_LAUNCH"
exec roslaunch "$USER_PACKAGE" "$USER_LAUNCH"
