#!/bin/bash
# RoboCup@Space 2026 の競技環境を、サンプル（ユーザープログラム）を動かす手前まで起動する。
# Docker が止まっていれば起動し、terminator の1つの窓を7つに分ける。左は起動したあとに打つ枠（飛行の経過・作業用）、右は触らない枠（カメラ（RTSP）・GSE・シミュレータ・採点・コンテナの中）。
# FRONT=0 を付けると、カメラの配信と映像の窓を始めない（枠は残る）
# 環境変数: RCJP_REPO（リポジトリの場所。ib2 が渡す）, TEAM, TRIAL, STAGE（採点プログラムの引数）,
#           COOL（起動を始める CPU の温度）, NO_TEMP=1（温度を読めない PC で、冷えるのを待たずに始める）
set -euo pipefail

# 飛行が続くと CPU が95℃を超えるので、起動の前に COOL ℃（既定 45）未満に冷えるのを待つ。10分待っても冷えなければ始めない
heat() { local z; for z in /sys/class/thermal/thermal_zone*; do [ "$(cat "$z/type")" = x86_pkg_temp ] && echo $(($(cat "$z/temp") / 1000)) && return; done; echo 0; }
if [ "$(heat)" = 0 ] && [ "${NO_TEMP:-0}" = 1 ]; then echo "CPU の温度を読めない。待たずに始める（NO_TEMP=1）"; else
[ "$(heat)" != 0 ] || { echo "NG: CPU の温度を読めない。確かめずに始めるには NO_TEMP=1 を付ける" >&2; exit 1; }
echo "CPU $(heat)℃。冷えるのを待つ"; sleep "${REST:-120}"
for _ in $(seq 48); do [ "$(heat)" -lt "${COOL:-45}" ] && break; sleep 10; done
t=$(heat); { [ "$t" -gt 0 ] && [ "$t" -lt "${COOL:-45}" ]; } || { echo "NG: CPU が ${t}℃で、${COOL:-45}℃未満を確かめられない。始めない" >&2; exit 1; }
echo "CPU ${t}℃で始める"
fi

REPO="${RCJP_REPO:?ib2 コマンドから使う（./ib2 start 3_1）}"
C=ib2_simulator_rcjp2026
TEAM="${TEAM:-test}"; TRIAL="${TRIAL:-1}"; STAGE="${STAGE:-1}"
SRC='source /opt/ros/noetic/setup.bash'
SIM='source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash'
GSE='source /home/nvidia/IB2/Int-Ball2_platform_gse/devel/setup.bash'

die() { echo "NG: $*" >&2; exit 1; }
rosexec() { docker exec "$C" bash -c "$SRC; $SIM; $*"; }
node_up() { rosexec "rosnode list | grep -qx $1" >/dev/null 2>&1; }
wait_for() { # 説明 コマンド 秒数
  local i; for ((i = 0; i < $3; i++)); do
    if rosexec "$2" >/dev/null 2>&1; then echo "OK: $1"; return 0; fi
    sleep 1
  done
  die "$1（${3}秒待っても確認できない）"
}
command -v terminator >/dev/null || die "terminator がない（sudo apt install terminator）"
[ -d "$REPO" ] || die "リポジトリがない: $REPO"
[ -n "${DISPLAY:-}" ] || die "DISPLAY が空。画面のあるターミナルで実行する"

if ! docker info >/dev/null 2>&1; then
  echo "Docker が応答しない。起動を試す"
  sudo -n systemctl start docker 2>/dev/null || die "Docker を起動できない。先に『sudo systemctl start docker』を実行する"
  for _ in $(seq 20); do docker info >/dev/null 2>&1 && break; sleep 1; done
  docker info >/dev/null 2>&1 || die "Docker が起動しなかった"
fi
echo "OK: Docker"

for img in ib2_simulator_rcjp2026:latest ib2_user:0.1; do
  docker image inspect "$img" >/dev/null 2>&1 || die "イメージがない: $img（main ブランチの launch/SETUP.md の3章でビルドする）"
done
if [ "$(docker inspect -f '{{.State.Running}}' ib2_simulator 2>/dev/null)" = true ]; then
  die "JAXA の ib2_simulator が動いている。ホストのネットワークを共有するため、先に docker stop ib2_simulator する"
fi

xhost +local:docker >/dev/null
(cd "$REPO" && mkdir -p shared_data_sim && env UID="$(id -u)" PWD="$REPO" docker compose up -d)
wait_for "コンテナ起動" "true" 30
# EXTRA=<フォルダ> を付けると、その中の設定（competition_*.yaml）をコンテナの中にだけ足す
if [ -n "${EXTRA:-}" ]; then for f in "$EXTRA"/*.yaml; do docker cp -q "$f" "$C:/home/nvidia/IB2/Int-Ball2_platform_simulator/src/rcjp_space_2026/score_manager/config/"; done; fi

# MODELS=<フォルダ> を付けると、その中の可搬物の3Dモデルを、同じくコンテナの中にだけ足す
if [ -n "${MODELS:-}" ]; then docker cp -q "$MODELS/." "$C:/home/nvidia/IB2/Int-Ball2_platform_simulator/src/rcjp_space_2026/score_manager/models/portable_objects/meshes/"; fi

CONF="${XDG_RUNTIME_DIR:-/tmp}/rcjp-terminator-run.conf"
if node_up /gazebo && node_up /score_manager_node; then
  echo "起動済み: 窓は開かない"
else
  P="$(cd "$(dirname "$0")" && pwd)/pane.sh"
  # 窓の大きさ。画面が小さい PC では、画面に収まるように縮める（上のバーなどの分を残す）
  win_w=1900; win_h=1400; screen=$(xdpyinfo 2>/dev/null | sed -n 's/.*dimensions: *\([0-9]*\)x\([0-9]*\) .*/\1 \2/p') || true
  if [ -n "$screen" ]; then
    read -r sw sh <<<"$screen"
    [ "$win_w" -le $((sw - 80)) ] || win_w=$((sw - 80)); [ "$win_h" -le $((sh - 100)) ] || win_h=$((sh - 100))
  fi
  # last_active_term は、開いた直後に入力できる枠（uuid が同じ「飛行の経過」）
  cat > "$CONF" <<CFG
[global_config]
[keybindings]
[profiles]
  [[default]]
    scrollback_lines = 5000
[layouts]
  [[rcjp]]
    [[[window0]]]
      type = Window
      parent = ""
      size = $win_w, $win_h
      position = 0:40
      last_active_term = 7c9e6679-7425-40de-944b-e07fc1f90ae7
      last_active_window = True
    [[[hp]]]
      type = HPaned
      parent = window0
      ratio = 0.6
    [[[left]]]
      type = VPaned
      parent = hp
      order = 0
      ratio = 0.65
    [[[t_work]]]
      type = Terminal
      parent = left
      order = 0
      profile = default
      title = 飛行の経過
      uuid = 7c9e6679-7425-40de-944b-e07fc1f90ae7
      command = env TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE $P work
    [[[t_sub]]]
      type = Terminal
      parent = left
      order = 1
      profile = default
      title = 作業用
      command = env TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE $P sub
    [[[right]]]
      type = VPaned
      parent = hp
      order = 1
      ratio = 0.2
    [[[t_front]]]
      type = Terminal
      parent = right
      order = 0
      profile = default
      title = カメラ（RTSP）
      command = $P front
    [[[right2]]]
      type = VPaned
      parent = right
      order = 1
      ratio = 0.25
    [[[t_gse]]]
      type = Terminal
      parent = right2
      order = 0
      profile = default
      title = GSE
      command = env TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE $P gse
    [[[right3]]]
      type = VPaned
      parent = right2
      order = 1
      ratio = 0.33
    [[[t_sim]]]
      type = Terminal
      parent = right3
      order = 0
      profile = default
      title = シミュレータ
      command = env TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE $P sim
    [[[right4]]]
      type = VPaned
      parent = right3
      order = 1
      ratio = 0.5
    [[[t_score]]]
      type = Terminal
      parent = right4
      order = 0
      profile = default
      title = 採点
      command = env TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE $P score
    [[[t_ros]]]
      type = Terminal
      parent = right4
      order = 1
      profile = default
      title = コンテナの中
      command = env TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE $P ros
[plugins]
CFG
  setsid terminator -u -g "$CONF" -l rcjp >/dev/null 2>&1 &
fi
wait_for "GSE" "rosnode list | grep -qx /platform_gui" 60
wait_for "Gazebo" "rosnode list | grep -qx /gazebo" 120
wait_for "RViz" "rosnode list | grep -qx /rviz" 120
wait_for "platform_manager" "rosnode list | grep -qx /platform_manager" 120
wait_for "採点プログラム（/competition_start）" "rosservice list | grep -q '^/competition_start\$'" 120

wait_for "Gazebo のサービス" "rosservice list | grep -q '^/gazebo/unpause_physics\$'" 120
# Gazebo の画面（gzclient）は表示だけで、CPU を1コア以上使うので閉じる。残すときは GUI=1。本体（gzserver）と RViz は止めない
if [ "${GUI:-0}" != 1 ]; then
  wait_for "Gazebo の画面" "pgrep -x gzclient" 60
  docker exec "$C" pkill -x gzclient; sleep 3
  rosexec "! pgrep -x gzclient && pgrep -x gzserver && rosnode list | grep -qx /rviz" >/dev/null && echo "OK: Gazebo の画面を閉じた（本体は動いている）" || die "Gazebo の画面を閉じたあと、本体を確認できない"
fi
rosexec "rosservice call /gazebo/unpause_physics" >/dev/null
echo "OK: シミュレーション開始（unpause）"
# 競技プログラムが動き出すまで、機体をドックの前に留める。留めないと、漂って壁に触れる
docker cp -q "$(dirname "$0")/hold.py" "$C:/tmp/hold.py"
docker exec "$C" pkill -f '[h]old\.py' || true          # 起動済みの環境で打ったとき、前のものを残さない。下と分けるのは、自分まで止めないため
docker exec -d "$C" bash -c "$SRC; $SIM; python3 -u /tmp/hold.py 2>&1 | grep --line-buffered -vE 'TF_REPEATED_DATA|buffer_core|^\$' >/tmp/hold.log"      # TF の警告が毎秒千行ほど出るので除く
held=; for _ in $(seq 90); do docker exec "$C" grep -q 留めた /tmp/hold.log 2>/dev/null && { held=1; break; }; sleep 1; done
if [ -n "$held" ]; then echo "OK: 航法を入れ、機体をドックの前に留めた"
else echo "注意: 機体を留められない。漂うので、早めに ./ib2 run を打つ（理由: $(docker exec "$C" tail -n 1 /tmp/hold.log 2>/dev/null)）"; fi
python3 -I "$(dirname "$0")/raise_terminator.py" "$CONF" >/dev/null 2>&1 || true
echo "完了: ここまでが『サンプルを動かす手前』。terminator の7ペインに、左は飛行の経過・作業用、右はカメラ（RTSP）・GSE・シミュレータ・採点・コンテナの中が出ている"
