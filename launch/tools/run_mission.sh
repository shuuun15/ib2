#!/bin/bash
# 左窓で実行する。提出用イメージを GSE と同じ手順で起動して競技を1回通し、ログ・記録・得点・撮った写真を results/ に保存する。
# ログと記録は飛んでいるあいだも書き足す。監視画面（monitor.py）は、このフォルダだけを読む
# 使い方: run_mission.sh [名前]（先に TEAM= TRIAL= STAGE= を付けて start.sh で起動しておく）。IMAGE= でイメージ、LIMIT= で待つ上限の秒数を変えられる
set -u
C=ib2_simulator_rcjp2026; U=ib2_user; IMAGE=${IMAGE:-ib2_team:01}; LIMIT=${LIMIT:-1500}
PKG=/home/nvidia/IB2/Int-Ball2_platform_simulator/src/rcjp_space_2026/score_manager
here=$(cd "$(dirname "$0")" && pwd); out="$here/../results/$(date +%m%d_%H%M%S)${1:+_$1}"; mkdir -p "$out"; out=$(cd "$out" && pwd)
SRC="source /opt/ros/noetic/setup.bash; source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash"
ros() { docker exec "$C" bash -c "$SRC; $*"; }
logs() { docker logs "$U" 2>&1; }
follow=()                                        # 裏で写しているもの。Ctrl+C でも残さない
trap 'kill "${follow[@]}" 2>/dev/null; rm -f "$out/running"' EXIT
echo $$ >"$out/running"                          # 飛行中の印

journal=
# 判断の記録を写し始める。ファイルの名前は、競技プログラムがログに出す
copy_journal() {
  [ -z "$journal" ] && journal=$(sed -nE 's/.*記録: (.*\.jsonl).*/\1/p' "$out/user.log" 2>/dev/null | tail -n 1) && [ -n "$journal" ] || return
  mkdir -p "$out/rcjp_log"; docker exec "$U" tail -n +1 -f "$journal" >"$out/rcjp_log/${journal##*/}" 2>/dev/null & follow+=($!)
}
kept=0
# 撮影の記録が増えたら、その時刻の正面カメラの画像を残す。カメラの配信（front.sh）が動いていなければ、何も残らない
keep_photos() {
  local shots clock name
  mapfile -t shots < <(sed -nE 's/^\{"kind": "shot", "clock": ([0-9.]+), "target": "([^"]*)".*/\1 \2/p' "$out"/rcjp_log/*.jsonl 2>/dev/null)
  for ((; kept < ${#shots[@]}; kept++)); do
    clock=${shots[kept]%% *}; name=${shots[kept]#* }; mkdir -p "$out/photos"
    name=$(printf '%s/photos/%02d_%s.jpg' "$out" $((kept + 1)) "${name//[^[:alnum:]_-]/_}")
    curl -sf -m 5 -o "$name.part" "http://127.0.0.1:8555/at?clock=$clock" && mv "$name.part" "$name"      # 書きかけの写真を見せない
  done
}

echo "[1/5] 答え合わせ用の記録を始める（本体のプログラムは使わない）"
docker cp -q "$here/truth.py" "$C:/tmp/truth.py"; docker exec "$C" bash -c "$SRC; exec python3 -u /tmp/truth.py /dev/fd/3 3>&1 >&2" >"$out/truth.jsonl" 2>"$out/contacts.txt" & follow+=($!)
echo "[2/5] ユーザープログラム（$IMAGE）を起動する"
ros "rosservice call /platform_manager/set_operation_type 'type: {type: 1}'" | sed 's/^/    set_operation_type /'
# DETECTOR=<ONNX> を付けると、起動直後のコンテナの中でだけ、物を見つけるモデルを差し替える（学習していない物の確認用）
if [ -n "${DETECTOR:-}" ]; then
  (for ((i = 0; i < 1200; i++)); do docker cp -q "$DETECTOR" "$U:/catkin_ws/src/rcjp_mission/data/objects.onnx" 2>/dev/null && { date +%s.%N >"$out/detector.txt"; break; }; sleep 0.05; done) &
fi
ros "rosservice call /platform_manager/user_node \"{command: 1, user: 'user_node', launch: 'user_node.launch', image: '$IMAGE'}\"" | sed 's/^/    user_node /'
for ((i = 0; i < 90; i++)); do logs | grep -q '\[mission\] ready' && break; sleep 1; done
logs | grep -q '\[mission\] ready' || { echo "NG: 起動できない"; logs | tail -40; }
docker logs -f "$U" >"$out/user.log" 2>&1 & follow+=($!)
if [ -n "${DETECTOR:-}" ]; then         # 本体が動き出す前に入れ替わったことを確かめる
  want=$(md5sum <"$DETECTOR"); have=$(docker exec "$U" cat /catkin_ws/src/rcjp_mission/data/objects.onnx | md5sum)
  began=$(docker exec "$U" bash -c 'p=$(pgrep -of mission_node.py); echo $(($(date +%s) - $(ps -o etimes= -p $p)))')
  echo "    モデルの差し替え $(cut -d. -f1 "$out/detector.txt") 本体の開始 $began" | tee -a "$out/detector.txt"
  [ "$want" = "$have" ] && [ "$(head -1 "$out/detector.txt" | cut -d. -f1)" -le "$began" ] || { echo "NG: モデルを差し替えられていない"; LIMIT=0; }
fi
echo "[3/5] User Logic 1 を始める"
ros "rosservice call /platform_manager/user_logic '{command: 1, logic: {id: 1}}'" | sed 's/^/    user_logic /'
n=0; begin=$(date +%s)
while (($(date +%s) - begin < LIMIT)); do
  mapfile -t new < <(logs | grep -aE '\[mission\]|WARN|ERROR|report_capture|Traceback|見張り|ずれた' | sed 's/\x1b\[[0-9;]*m//g' | tail -n +$((n + 1)))
  for l in "${new[@]}"; do printf '%4d s  %s\n' $(($(date +%s) - begin)) "$l"; done; n=$((n + ${#new[@]}))
  copy_journal; keep_photos
  printf '%s\n' "${new[@]}" | grep -qE '\[mission\] (complete|failed|stopped)' && break
  docker inspect "$U" >/dev/null 2>&1 || { echo "NG: ユーザーコンテナが消えた"; break; }
  sleep 1
done
sleep 4
echo "[4/5] 記録を集める: $out"
ros "pkill -INT -f truth.py"; sleep 1
kill "${follow[@]}" 2>/dev/null; wait "${follow[@]}" 2>/dev/null      # 書き足しを終えてから、そろった写しで置き換える
logs >"$out/user.log"; docker cp -q "$U:/root/.ros/rcjp_log" "$out/" 2>/dev/null
team=$(ros "rosparam get /competition/team_name" | tr -d "\"'"); docker cp -q "$C:$PKG/scores/$team/score.yaml" "$out/score.yaml" 2>/dev/null
echo "[5/5] ユーザープログラムを止める"
ros "rosservice call /platform_manager/user_node '{command: 0}'" | sed 's/^/    user_node stop /'
python3 -I - "$out/score.yaml" <<'P'
import re, sys
try: t = open(sys.argv[1]).read()
except OSError: sys.exit("得点の記録がない")
i = max(t.rfind("- stage"), t.rfind("- docking_task"), t.rfind("\n- ")); print("得点の記録（最後の1回）:"); print(t[i:].strip())
P
