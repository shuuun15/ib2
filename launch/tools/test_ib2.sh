#!/bin/bash
# ib2 コマンドの分岐を、本物のシミュレータを使わずに確かめる。使い方: tools/test_ib2.sh
src=$(cd "$(dirname "$0")/.." && pwd); T=$(mktemp -d); trap 'kill $(cat "$T"/screens 2>/dev/null) 2>/dev/null; rm -rf "$T"' EXIT; bad=0
mkdir -p "$T/run/tools" "$T/bin" "$T/xdg" "$T/run/data" "$T/run/.venv/bin" "$T/repo/score_manager/config"
cp "$src/ib2" "$T/run/"; echo x >"$T/run/data/jpm.dae"; touch "$T/repo/score_manager/config/competition_1_2.yaml"; : >"$T/up"
export XDG_RUNTIME_DIR=$T/xdg RCJP_REPO=$T/repo PATH=$T/bin:$PATH T
printf '#!/bin/bash\n[ "$1" = ps ] && cat "$T/up"; if [ "$1" = run ]; then [ -e "$T/noimage" ] && exit 1; tar -C "$T/image" -c src data; fi; exit 0\n' >"$T/bin/docker"
mkdir -p "$T/image/src/rcjp_mission" "$T/image/data"; echo x >"$T/image/src/rcjp_mission/spots.py"
printf '#!/bin/bash\necho "$*" >>"$T/pkill"\n' >"$T/bin/pkill"
printf '#!/bin/bash\necho "start $TRIAL $STAGE GUI=$GUI EXTRA=${EXTRA:-} MODELS=${MODELS:-}" >>"$T/calls"; [ -e "$T/broken" ] && exit 1; echo ib2_simulator_rcjp2026 >"$T/up"\n' >"$T/run/tools/start.sh"
printf '#!/bin/bash\necho "run $1 $IMAGE" >>"$T/calls"; mkdir -p "$T/run/results/0101_000000_$1"\n' >"$T/run/tools/run_mission.sh"
printf '#!/bin/bash\n: >"$T/up"\n' >"$T/run/tools/stop.sh"
echo 'print("summary")' >"$T/run/tools/result.py"
printf '#!/bin/bash\necho "front $*" >>"$T/calls"\n' >"$T/run/tools/front.sh"; touch "$T/bin/google-chrome"; : >"$T/screens"
printf 'import os, sys, time\nT = os.environ["T"]\nopen(T + "/calls", "a").write(" ".join(["monitor"] + sys.argv[1:]) + "\\n")\nopen(T + "/screens", "a").write("%%d\\n" %% os.getpid())\ntime.sleep(60)\n' >"$T/run/tools/monitor.py"
cat >"$T/run/.venv/bin/python" <<'P'
#!/bin/bash
[[ $1 == *floorplan.py ]] && { echo "floor $2" >>"$T/calls"; [ ! -e "$T/broken" ] && echo '[]' >"$3"; exit; }
[[ $1 == *new_stage.py ]] || exit 0
[ -e "$T/broken" ] && exit 1
[ "$4 $5" = "--count 6" ] && [ -s "$RCJP_CODE/rcjp_mission/spots.py" ] || exit 1
for n in 3_1 3_2 3_3 4_1 4_2 4_3; do echo "fixed" >"$3/competition_$n.yaml"; echo "1回目で合格: $3/competition_$n.yaml（seed 1）"; done; echo r >"$3/rules.yaml"
P
chmod +x "$T"/bin/* "$T"/run/tools/*.sh "$T/run/.venv/bin/python"; : >"$T/calls"
b() { out=$("$T/run/ib2" "$@" 2>&1 </dev/null); code=$?; }
ok() { if eval "$2"; then echo "ok   $1"; else echo "FAIL $1"; echo "$out" | sed 's/^/     /'; bad=1; fi; }

b; ok "引数なしは使い方" '[ $code = 0 ] && grep -q setup <<<"$out"'
b fly; ok "知らないコマンド" '[ $code = 1 ] && grep -q "NG: 知らない" <<<"$out"'
b start 9_3; ok "ない配置は起動しない" '[ $code = 1 ] && [ ! -s "$T/calls" ] && grep -q "ib2 make" <<<"$out"'
b start 3_4; ok "番号の形が違う" '[ $code = 1 ] && [ ! -s "$T/calls" ]'
b run; ok "起動前の run" '[ $code = 1 ] && grep -q "起動していない" <<<"$out"'
b clean; ok "消すものがない clean" '[ $code = 0 ] && grep -q "消すものはない" <<<"$out"'
b make; ok "make で6つ" '[ $code = 0 ] && [ "$(ls "$T"/run/stages/competition_*.yaml | wc -l)" = 6 ] && [ ! -e "$T/run/stages/.new" ] && [ "$(grep -c 合格 <<<"$out")" = 6 ]'
echo mine >"$T/run/stages/competition_3_1.yaml"
b make; ok "2回目の make は前の配置を残す" '[ $code = 0 ] && grep -qx mine "$T"/run/stages/old/*/competition_3_1.yaml && grep -qx fixed "$T/run/stages/competition_3_1.yaml"'
echo keep >"$T/run/stages/competition_3_1.yaml"; touch "$T/broken"
b make; ok "失敗した make は前の配置をそのままにする" '[ $code = 1 ] && grep -qx keep "$T/run/stages/competition_3_1.yaml"'
b start 3_1; ok "起動の失敗" '[ $code = 1 ] && grep -q "ib2 stop" <<<"$out" && [ ! -e "$T/xdg/ib2run.state" ]'
rm "$T/broken"; : >"$T/calls"; touch "$T/noimage"
b make; ok "イメージがない make は前の配置をそのままにする" '[ $code = 1 ] && grep -q "4章" <<<"$out" && grep -qx keep "$T/run/stages/competition_3_1.yaml"'
rm "$T/noimage"
b start 3_1; ok "自作の配置で起動" '[ $code = 0 ] && grep -qx "start 3 1 GUI=0 EXTRA=$T/run/stages MODELS=$T/run/models" "$T/calls"'
b start 3_2; ok "二重の起動" '[ $code = 1 ] && grep -q "もう動いている" <<<"$out"'
b clean; ok "動いている間の clean" '[ $code = 1 ] && [ -e "$T/run/stages/competition_3_1.yaml" ]'
b run; ok "run" '[ $code = 0 ] && grep -qx "run t3_s1 ib2_team:01" "$T/calls" && grep -q summary <<<"$out"'
b run; ok "2回目の run" '[ $code = 1 ] && [ "$(grep -c ^run "$T/calls")" = 1 ]'
b stop; ok "stop で自分の窓だけ閉じる" '[ $code = 0 ] && grep -q "rcjp-terminator-run" "$T/pkill" && [ ! -e "$T/xdg/ib2run.state" ]'
b start 1_2 --gui; ok "公式の配置と --gui" '[ $code = 0 ] && grep -qx "start 1 2 GUI=1 EXTRA= MODELS=" "$T/calls"'
b stop
for a in n yes ''; do out=$("$T/run/ib2" clean <<<"$a" 2>&1); code=$?; ok "clean に「$a」" '[ $code = 0 ] && [ -e "$T/run/stages/competition_3_1.yaml" ] && [ -d "$T/run/results" ]'; done
out=$(printf 'x\nn\ny\n' | "$T/run/ib2" clean 2>&1); code=$?; ok "clean は y か n まで聞き直し、n なら消さない" '[ $code = 0 ] && [ "$(grep -o "y か n" <<<"$out" | wc -l)" = 1 ] && grep -q "何も消していない" <<<"$out" && [ -e "$T/run/stages/competition_3_1.yaml" ]'
out=$("$T/run/ib2" clean <<<y 2>&1); code=$?; ok "clean に y" '[ $code = 0 ] && [ -z "$(ls -A "$T/run/stages" "$T/run/results" | grep -v :)" ] && [ -e "$T/run/data/jpm.dae" ]'
mkdir -p "$T/int-ball2_simulator/rcjp_space_2026" "$T/home/int-ball2_simulator/rcjp_space_2026"      # 公式のリポジトリの場所
where() { out=$(env -u RCJP_REPO HOME="$T/home" "$T/run/ib2" check 2>&1); }
rmdir "$T/home/int-ball2_simulator/rcjp_space_2026"; where; ok "隣のリポジトリを使う" 'grep -q "OK: 公式" <<<"$out"'
rmdir "$T/int-ball2_simulator/rcjp_space_2026"; mkdir -p "$T/home/int-ball2_simulator/rcjp_space_2026"; where; ok "ホームの下のリポジトリを使う" 'grep -q "OK: 公式" <<<"$out"'
rmdir "$T/home/int-ball2_simulator/rcjp_space_2026"; where; ok "どちらもなければ場所を示す" 'grep -q "NG: 公式.*$T/home/int-ball2_simulator" <<<"$out"'
# --- 監視画面 ---
opened() { local i; for i in $(seq 50); do [ "$(wc -l <"$T/screens" 2>/dev/null || echo 0)" = "$1" ] && return 0; sleep 0.1; done; return 1; }      # n 枚目が開くまで待つ
alive() { kill -0 "$(sed -n "$1p" "$T/screens")" 2>/dev/null; }
: >"$T/calls"
b monitor; ok "monitor は裏で開き、すぐ戻る" '[ $code = 0 ] && opened 1 && alive 1 && grep -qx monitor "$T/calls" && grep -qx "front close" "$T/calls" && grep -qx "floor $T/run/data/jpm.dae" "$T/calls"'
: >"$T/calls"
b monitor; ok "2回目の monitor は前の画面を閉じて開く" '[ $code = 0 ] && opened 2 && alive 2 && ! alive 1 && ! grep -q floor "$T/calls"'
b stop; ok "stop で監視画面も閉じる" '[ $code = 0 ] && ! alive 2'
b stop; ok "監視画面がないときの stop" '[ $code = 0 ]'
echo $$ >"$T/xdg/ib2_monitor.pid"; b stop; ok "番号が使い回されていても、ほかのものは止めない" '[ $code = 0 ]'
b make; b start 3_1; : >"$T/calls"
b monitor; ok "起動したあとは次の飛行を待つ" '[ $code = 0 ] && opened 3 && grep -qx "monitor --wait" "$T/calls"'
b run; : >"$T/calls"; rm "$T/run/data/floor.json"; touch "$T/broken"
b monitor; ok "実行したあとはその回を見せる。壁の線を作れなくても開く" '[ $code = 0 ] && opened 4 && grep -qx monitor "$T/calls" && grep -q "線なし" <<<"$out"'
rm "$T/broken"; here=$PWD; cd "$T/run"; b monitor --replay results/0101_000000_t3_s1; cd "$here"
ok "回を選んで見返す" '[ $code = 0 ] && opened 5 && grep -qx "monitor --replay $T/run/results/0101_000000_t3_s1" "$T/calls"'
b monitor --replay "$T/none"; ok "見返す回がない" '[ $code = 1 ] && grep -q "NG: 見返す" <<<"$out" && alive 5'
b monitor --replay; ok "見返す回の指定がない" '[ $code = 1 ] && alive 5'
b monitor fast; ok "monitor の知らない指定" '[ $code = 1 ] && alive 5'
b stop
out=$(PATH=/usr/bin:/bin; hash -r; command() { [ "$1" = -v ] && [ "$2" = google-chrome ] && return 1; builtin command "$@"; }; export -f command; "$T/run/ib2" monitor 2>&1 </dev/null); code=$?; ok "Chrome がない" '[ $code = 1 ] && grep -q "NG: Chrome" <<<"$out"'
# --- 公式のリポジトリの場所 ---
rm -f "$T/run/stages"/*.yaml; : >"$T/calls"
out=$(RCJP_REPO=$T/none "$T/run/ib2" make 2>&1 </dev/null); code=$?; ok "リポジトリがない make" '[ $code = 1 ] && grep -q "NG: 公式のリポジトリがない.*$T/none.*ib2 setup" <<<"$out"'
echo x >"$T/run/stages/competition_3_1.yaml"
out=$(RCJP_REPO=$T/none "$T/run/ib2" start 3_1 2>&1 </dev/null); code=$?; ok "リポジトリがない start は、冷えるのを待つ前に止まる" '[ $code = 1 ] && grep -q "NG: 公式のリポジトリがない" <<<"$out" && [ ! -s "$T/calls" ]'
printf '#!/bin/bash\nexit 0\n' >"$T/run/.venv/bin/pip"; chmod +x "$T/run/.venv/bin/pip"
b setup; ok "setup に渡した場所を覚える" '[ "$(cat "$T/run/data/repo")" = "$T/repo" ]'
where; ok "次からは指定がなくても、覚えた場所を使う" 'grep -q "OK: 公式" <<<"$out"'
out=$(RCJP_REPO=$T/none "$T/run/ib2" setup 2>&1 </dev/null); ok "ない場所は覚えない" '[ "$(cat "$T/run/data/repo")" = "$T/repo" ]'
# --- 左の枠の tmux ---
name() { (cd "$1" && sed -n 's/^SERVER=/SERVER=/p' tools/pane.sh | (here=$PWD/tools; eval "$(cat)"; echo "$SERVER")); }
mkdir -p "$T/other/tools"; cp "$src/tools/pane.sh" "$T/run/tools/"; cp "$src/tools/pane.sh" "$T/other/tools/"
ok "フォルダごとに別の tmux を使う" '[ -n "$(name "$T/run")" ] && [ "$(name "$T/run")" = "$(name "$T/run")" ] && [ "$(name "$T/run")" != "$(name "$T/other")" ]'
[ $bad = 0 ] && echo "すべて成功" || echo "失敗あり"; exit $bad
