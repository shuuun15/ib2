#!/bin/bash
# terminator の各ペインの中身。使い方: pane.sh front|gse|sim|score|work|sub|ros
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
here="$(cd "$(dirname "$0")" && pwd)"
SERVER=ib2run-$(cksum <<<"$here" | cut -d " " -f 1)      # 別の場所に取得した ib2 の画面につながないように、フォルダごとに分ける
# 左の枠は tmux にしておき、外からもコマンドを送れて、ログを画面で見られるようにする。使い方: attach <セッション> <ウィンドウ>
# セッションは窓を閉じても残るので、次の起動ではつなぎ直すだけになる。枠ごとに分けるのは、同じセッションにつなぐと同じ画面が出るため
attach() {
  local T="tmux -u -L $SERVER"
  $T has-session -t "=$1" 2>/dev/null || $T -f "$here/tmux.conf" new-session -d -s "$1" -n "$2" -c "$here/.."
  $T list-windows -t "=$1" -F '#W' | grep -qx "$2" || $T new-window -d -t "=$1:" -n "$2" -c "$here/.."
  $T set -g status off            # 前から動いているサーバーは tmux.conf を読み直さないので、ここでも消す
  $T attach -t "=$1:$2"
}

[ "$role" = ros ] && title "コンテナの中" && echo "コンテナ $C が動くのを待っています"
until docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null | grep -q true; do sleep 1; done

case "$role" in
  front)                          # フロントカメラの認識結果を RTSP で出す。FRONT=0 なら始めない
    title "カメラ（RTSP）"
    [ "${FRONT:-1}" = 1 ] && "$here/front.sh"
    echo; echo "[front] 配信は動いていません。始めるには: ${here/#$HOME/\~}/front.sh"
    exec bash ;;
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
  work) title "飛行の経過"; attach ib2 run ;;
  sub) title "作業用"; attach sub sub ;;
  ros)
    title "コンテナの中"
    run "$SRC; $SIM; exec bash"
    echo; docker inspect -f '{{.State.Running}}' "$C" 2>/dev/null | grep -q true && echo "[ros] コンテナから抜けました。" || echo "[ros] コンテナが止まりました。"
    echo "ここからはホストのシェル。入り直すには（コンテナが起動するまで待つ）: $here/pane.sh ros"
    exec bash ;;
  *) echo "不明な role: $role"; exit 1 ;;
esac
echo; echo "[$role] 終了しました。ここからはホストのシェル"
exec bash
