#!/bin/bash
# terminator の各ペインで動かすプロセス。使い方: [TEAM=.. TRIAL=.. STAGE=..] pane.sh gse|sim|score|work|log
# 前のプロセスが立ち上がるまで待ってから、コンテナ内で直接実行する。止まったあとにもう一度実行すれば再起動になる。
C=ib2_simulator_rcjp2026
TEAM="${TEAM:-test}"; TRIAL="${TRIAL:-1}"; STAGE="${STAGE:-1}"
SRC='source /opt/ros/noetic/setup.bash'
SIM='source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash'
GSE='source /home/nvidia/IB2/Int-Ball2_platform_gse/devel/setup.bash'
role="${1:?role}"

ros() { docker exec "$C" bash -c "$SRC; $SIM; $*" >/dev/null 2>&1; }
# 強制終了したノードは名前だけがマスターに残るので、一覧にあっても接続を拒否されるものは止まっているとみなす
node_up() { ros "rosnode list | grep -qx $1 && ! rosnode ping -c 1 $1 2>&1 | grep -q 'connection refused'"; }
wait_node() {
  local i; node_up "$1" && return 0
  echo "$1 が立ち上がるのを待っています（Ctrl+C で中止）"
  for ((i = 0; i < ${2:-180}; i++)); do node_up "$1" && return 0; sleep 1; done
  echo "待っても $1 が出ない"; return 1
}
run() { docker exec -it "$C" bash -c "$1"; }
title() { printf '\033]0;%s\007' "$1"; }
skip() { trap - EXIT; echo "$1 は起動済み"; exit 0; }
# Gazebo は一時停止の状態で起動するので、採点プログラムがそろったら再生する（再起動のときは start.sh が動いていないため）
unpause_when_ready() {
  local i; wait_node /score_manager_node 180 || return
  for ((i = 0; i < 120; i++)); do ros "rosservice list | grep -qx /competition_start" && break; sleep 1; done
  ros "rosservice call /gazebo/unpause_physics"
}
hint() {
  echo; echo "[$role] 終了しました。再起動: ↑ キーで起動コマンドを出して Enter"
  case "$role" in
    gse) echo "ROS マスターも止まったので、シミュレータと採点も Ctrl+C で止めてから、3つとも再起動する" ;;
    sim) echo "採点も Ctrl+C で止めてから、両方とも再起動する（採点がそろうとシミュレーションが再生される）" ;;
  esac
}

case "$role" in gse|sim|score|work|log) ;; *) echo "不明な role: $role"; exit 1 ;; esac
trap hint EXIT
trap 'exit 130' INT  # 待っている間の Ctrl+C

if ! docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null | grep -q true; then
  echo "コンテナ $C が動くのを待っています（止めたあとなら start.sh を実行する。Ctrl+C で中止）"
  until docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null | grep -q true; do sleep 1; done
fi

case "$role" in
  gse)
    title "GSE"
    node_up /platform_gui && skip "GSE"
    run "$SRC; $GSE; roslaunch platform_gui bringup.launch" ;;
  sim)
    title "シミュレータ"
    wait_node /platform_gui 120 || exit 1
    node_up /gazebo && skip "シミュレータ"
    run "$SRC; $SIM; rosrun platform_sim_tools simulator_bringup.sh" ;;
  score)
    title "採点"
    wait_node /gazebo 180 && wait_node /rviz 180 && wait_node /platform_manager 180 || exit 1
    node_up /score_manager_node && skip "採点"
    unpause_when_ready </dev/null >/dev/null 2>&1 & waiter=$!
    run "$SRC; $SIM; roslaunch score_manager score_manager.launch team:=$TEAM trial:=$TRIAL stage:=$STAGE"
    kill "$waiter" 2>/dev/null ;;
  work)
    title "作業（コンテナ内）"
    echo "ROS 読み込み済みのコンテナ内シェル。サンプルの起動や rostopic などはここで行う"
    run "$SRC; $SIM; exec bash" ;;
  log)
    title "ユーザープログラムのログ"
    echo "ユーザーコンテナ ib2_user を待っています。User Container を Start すると、ここにログが出ます（Ctrl+C で中止）"
    shown=
    while true; do
      # 作られただけで動いていないコンテナは飛ばす。起動し直されたら、もう一度出す
      now=$(docker inspect -f '{{if ne .State.Status "created"}}{{.Id}} {{.State.StartedAt}}{{end}}' ib2_user 2>/dev/null)
      if [ -n "$now" ] && [ "$now" != "$shown" ]; then
        shown=$now
        docker logs -f ib2_user
        echo "--- ib2_user が止まりました。次の起動を待っています ---"
      fi
      sleep 1
    done ;;
esac
