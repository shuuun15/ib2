#!/bin/bash
# RoboCup@Space 2026 の競技環境を、サンプル（ユーザープログラム）を動かす手前まで起動する。
# Docker が止まっていれば起動し、terminator の1つの窓を5分割し、GSE・シミュレータ・採点・作業用シェル・ユーザープログラムのログをそれぞれのペインに出す。
# 環境変数: RCJP_REPO（リポジトリの場所）, TEAM, TRIAL, STAGE（採点プログラムの引数）
set -euo pipefail

REPO="${RCJP_REPO:-$HOME/int-ball2_simulator/rcjp_space_2026}"
C=ib2_simulator_rcjp2026
TEAM="${TEAM:-test}"; TRIAL="${TRIAL:-1}"; STAGE="${STAGE:-1}"
SRC='source /opt/ros/noetic/setup.bash'
SIM='source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash'
GSE='source /home/nvidia/IB2/Int-Ball2_platform_gse/devel/setup.bash'

die() { echo "NG: $*" >&2; exit 1; }
rosexec() { docker exec "$C" bash -c "$SRC; $SIM; $*"; }
# 強制終了したノードは名前だけがマスターに残るので、一覧にあっても接続を拒否されるものは止まっているとみなす
node_check() { echo "rosnode list | grep -qx $1 && ! rosnode ping -c 1 $1 2>&1 | grep -q 'connection refused'"; }
node_up() { rosexec "$(node_check "$1")" >/dev/null 2>&1; }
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
  docker image inspect "$img" >/dev/null 2>&1 || die "イメージがない: $img（手順書の3章でビルドする）"
done
if [ "$(docker inspect -f '{{.State.Running}}' ib2_simulator 2>/dev/null)" = true ]; then
  die "JAXA の ib2_simulator が動いている。ホストのネットワークを共有するため、先に docker stop ib2_simulator する"
fi

xhost +local:docker >/dev/null
(cd "$REPO" && mkdir -p shared_data_sim && env UID="$(id -u)" PWD="$REPO" docker compose up -d)
wait_for "コンテナ起動" "true" 30

if node_up /gazebo && node_up /score_manager_node; then
  echo "起動済み: 窓は開かない"
else
  CONF="${XDG_RUNTIME_DIR:-/tmp}/rcjp-terminator.conf"
  # 各ペインはホストの bash。起動コマンドが履歴に残るので、止まったあとは「↑ → Enter」で再起動できる
  P="TEAM=$TEAM TRIAL=$TRIAL STAGE=$STAGE bash --rcfile $(cd "$(dirname "$0")" && pwd)/pane.bashrc"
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
      size = 1900, 1000
      position = 0:40
    [[[hp]]]
      type = HPaned
      parent = window0
      ratio = 0.5
    [[[left]]]
      type = VPaned
      parent = hp
      order = 0
      ratio = 0.5
    [[[t_work]]]
      type = Terminal
      parent = left
      order = 0
      profile = default
      command = env PANE_ROLE=work $P
    [[[t_log]]]
      type = Terminal
      parent = left
      order = 1
      profile = default
      command = env PANE_ROLE=log $P
    [[[right]]]
      type = VPaned
      parent = hp
      order = 1
      ratio = 0.34
    [[[t_gse]]]
      type = Terminal
      parent = right
      order = 0
      profile = default
      command = env PANE_ROLE=gse $P
    [[[right2]]]
      type = VPaned
      parent = right
      order = 1
      ratio = 0.5
    [[[t_sim]]]
      type = Terminal
      parent = right2
      order = 0
      profile = default
      command = env PANE_ROLE=sim $P
    [[[t_score]]]
      type = Terminal
      parent = right2
      order = 1
      profile = default
      command = env PANE_ROLE=score $P
[plugins]
CFG
  setsid terminator -u -g "$CONF" -l rcjp >/dev/null 2>&1 &
fi
wait_for "GSE" "$(node_check /platform_gui)" 60
wait_for "Gazebo" "$(node_check /gazebo)" 120
wait_for "RViz" "$(node_check /rviz)" 120
wait_for "platform_manager" "$(node_check /platform_manager)" 120
wait_for "採点プログラム（/competition_start）" "rosservice list | grep -q '^/competition_start\$'" 120

wait_for "Gazebo のサービス" "rosservice list | grep -q '^/gazebo/unpause_physics\$'" 120
rosexec "rosservice call /gazebo/unpause_physics" >/dev/null
echo "OK: シミュレーション開始（unpause）"
python3 -I "$(dirname "$0")/raise_terminator.py" >/dev/null 2>&1 || true
echo "完了: ここまでが『サンプルを動かす手前』。GSE・シミュレータ・採点・作業用・ログは terminator の5ペインに出ている"
