#!/bin/bash
# terminator の各ペインの中身。使い方: pane.sh gse|sim|score|work
# 前のプロセスが立ち上がるまで待ってから、コンテナ内で直接実行する。
C=ib2_simulator_rcjp2026
TEAM="${TEAM:-test}"; TRIAL="${TRIAL:-1}"; STAGE="${STAGE:-1}"
SRC='source /opt/ros/noetic/setup.bash'
SIM='source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash'
GSE='source /home/nvidia/IB2/Int-Ball2_platform_gse/devel/setup.bash'
role="${1:?role}"

ros() { docker exec "$C" bash -c "$SRC; $SIM; $*" >/dev/null 2>&1; }
node_up() { ros "rosnode list | grep -qx $1"; }
wait_node() { local i; for ((i = 0; i < ${2:-180}; i++)); do node_up "$1" && return 0; sleep 1; done; echo "待っても $1 が出ない"; return 1; }
run() { docker exec -it "$C" bash -c "$1"; }
title() { printf '\033]0;%s\007' "$1"; }

until docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null | grep -q true; do sleep 1; done

case "$role" in
  gse)
    title "GSE"
    if node_up /platform_gui; then echo "GSE は起動済み"; else run "$SRC; $GSE; roslaunch platform_gui bringup.launch"; fi ;;
  sim)
    title "シミュレータ"
    wait_node /platform_gui 120 || exec bash
    if node_up /gazebo; then echo "シミュレータは起動済み"; else run "$SRC; $SIM; rosrun platform_sim_tools simulator_bringup.sh"; fi ;;
  score)
    title "採点"
    wait_node /gazebo 180 && wait_node /rviz 180 && wait_node /platform_manager 180 || exec bash
    if node_up /score_manager_node; then echo "採点は起動済み"; else run "$SRC; $SIM; roslaunch score_manager score_manager.launch team:=$TEAM trial:=$TRIAL stage:=$STAGE"; fi ;;
  work)
    title "作業（コンテナ内）"
    echo "ROS 読み込み済みのコンテナ内シェル。サンプルの起動や rostopic などはここで行う"
    run "$SRC; $SIM; exec bash" ;;
  *) echo "不明な role: $role"; exit 1 ;;
esac
echo; echo "[$role] 終了しました。ここからはホストのシェル"
exec bash
