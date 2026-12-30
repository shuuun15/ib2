#!/bin/bash
# 左窓で実行する。提出用イメージを GSE と同じ手順で起動して競技を1回通し、ログ・記録・得点を results/ に保存する。
# 使い方: run_mission.sh [名前]（先に TEAM= TRIAL= STAGE= を付けて start.sh で起動しておく）。IMAGE= でイメージ、LIMIT= で待つ上限の秒数を変えられる
set -u
C=ib2_simulator_rcjp2026; U=ib2_user; IMAGE=${IMAGE:-ib2_team:01}; LIMIT=${LIMIT:-1500}
PKG=/home/nvidia/IB2/Int-Ball2_platform_simulator/src/rcjp_space_2026/score_manager
here=$(cd "$(dirname "$0")" && pwd); out="$here/../results/$(date +%m%d_%H%M%S)${1:+_$1}"; mkdir -p "$out"; out=$(cd "$out" && pwd)
ros() { docker exec "$C" bash -c "source /opt/ros/noetic/setup.bash; source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash; $*"; }
logs() { docker logs "$U" 2>&1; }

echo "[1/5] 答え合わせ用の記録を始める（本体のプログラムは使わない）"
docker cp -q "$here/truth.py" "$C:/tmp/truth.py"; ros "exec python3 -u /tmp/truth.py /tmp/truth.jsonl" >"$out/contacts.txt" 2>&1 &
echo "[2/5] ユーザープログラム（$IMAGE）を起動する"
ros "rosservice call /platform_manager/set_operation_type 'type: {type: 1}'" | sed 's/^/    set_operation_type /'
# DETECTOR=<ONNX> を付けると、起動直後のコンテナの中でだけ、物を見つけるモデルを差し替える（学習していない物の確認用）
if [ -n "${DETECTOR:-}" ]; then
  (for ((i = 0; i < 1200; i++)); do docker cp -q "$DETECTOR" "$U:/catkin_ws/src/rcjp_mission/data/objects.onnx" 2>/dev/null && { date +%s.%N >"$out/detector.txt"; break; }; sleep 0.05; done) &
fi
ros "rosservice call /platform_manager/user_node \"{command: 1, user: 'user_node', launch: 'user_node.launch', image: '$IMAGE'}\"" | sed 's/^/    user_node /'
for ((i = 0; i < 90; i++)); do logs | grep -q '\[mission\] ready' && break; sleep 1; done
logs | grep -q '\[mission\] ready' || { echo "NG: 起動できない"; logs | tail -40; }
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
  printf '%s\n' "${new[@]}" | grep -qE '\[mission\] (complete|failed|stopped)' && break
  docker inspect "$U" >/dev/null 2>&1 || { echo "NG: ユーザーコンテナが消えた"; break; }
  sleep 1
done
sleep 4
echo "[4/5] 記録を集める: $out"
logs >"$out/user.log"; docker cp -q "$U:/root/.ros/rcjp_log" "$out/" 2>/dev/null
ros "pkill -INT -f truth.py"; sleep 1; docker cp -q "$C:/tmp/truth.jsonl" "$out/truth.jsonl"
team=$(ros "rosparam get /competition/team_name" | tr -d "\"'"); docker cp -q "$C:$PKG/scores/$team/score.yaml" "$out/score.yaml" 2>/dev/null
echo "[5/5] ユーザープログラムを止める"
ros "rosservice call /platform_manager/user_node '{command: 0}'" | sed 's/^/    user_node stop /'
python3 -I - "$out/score.yaml" <<'P'
import re, sys
try: t = open(sys.argv[1]).read()
except OSError: sys.exit("得点の記録がない")
i = max(t.rfind("- stage"), t.rfind("- docking_task"), t.rfind("\n- ")); print("得点の記録（最後の1回）:"); print(t[i:].strip())
P
