---
name: rcjp-space-fly
description: RoboCup@Space（Int-Ball2）のシミュレータで競技の飛行をするとき。「シミュレータで飛ばして」「新しい配置で飛行して」「配置を作って確かめて」と頼まれたときに使う。環境を起動するだけのときや、コードを直すだけのときは使わない。
---

# 新しい配置を作って飛ばす

本番の配置は公開されないので、飛ばすたびに新しい配置を作ります。順番は空きの確認、配置の作成、起動、飛行、結果の確認、後片付けです。公式の配置や同じ配置で飛ばすように頼まれたときは、作成を省きます。

作業には `ib2` コマンドを使います。シェルの変数は呼び出しをまたいで残らないので、使うコマンドの中で次の3つを定義します。

```bash
L=~/erasers_ws/ib2/run                     # ib2 コマンドのあるフォルダ
K=~/.claude/skills/rcjp-space-fly/scripts
T="tmux -L ib2run-$(cksum <<<"$(cd $L/tools && pwd)" | cut -d " " -f 1)"      # 左の枠。名前はフォルダごとに違う（tools/pane.sh と同じ決め方）
```

## 1. 使ってよいかを確かめる

`docker ps` を見ます。自分が起動していないコンテナが動いていれば、使ってよいかを利用者に聞きます。ほかのセッションもシミュレータを使います。続けて `$L/ib2 check` を実行し、`すべてそろっている` と出ることを確かめます。

## 2. 版（イメージ）を確かめる

飛ばすのは、イメージ `ib2_team:01` に入っている競技プログラムです。コードを直したあとは、イメージを作り直してから飛ばします。作り方は `ercup2026` ブランチの `docs/SETUP.md` の4章にあります。

## 3. 配置を作る

```bash
$L/ib2 make
```

6つの配置（`3_1` `4_1` `3_2` `4_2` `3_3` `4_3`）ができ、撮影対象、ダミー、人数の表が出ます。`_` の右はステージで、1、2、3の宇宙飛行士は0人、1人、2人です。前の配置は `$L/stages/old/` に移ります。

どの配置にも、公式の部品と未知の物体を混ぜます。未知の物体は、競技プログラムが学習していない物です。次の3つで、`$L/tools/unknown.yaml` に書いてあります。

| 名前 | 物 | 3Dモデル | 位置 |
|---|---|---|---|
| `camera` | カメラ | 公式リポジトリの履歴にあった形 | 自分で決めた |
| `flashlight` | 懐中電灯 | Google Scanned Objects（CC BY 4.0） | 自分で決めた |
| `coke` | コーラの缶 | 公式の部品 | 公式の `rules.yaml` |

- コーラは公式の部品ですが、未知の物体に数えます。競技プログラムの側でも学習から外す方針です。
- `camera` と `flashlight` は、3Dモデルが `$L/models/` にあるときだけ使います。入れ方は `launch/SETUP.md` の4章にあります。
- どちらも公式の `rules.yaml` にないので、起動のときにコンテナの中にだけ足します。公式のリポジトリは変えません。
- 物と人の位置は名前ごとに1か所に決まっています。`camera` と `flashlight` は、物も位置も本番と同じとは限りません。位置を変えるときは `unknown.yaml` を直します。

`make` は、名前と人数、対象と宇宙飛行士の壁への食い込み、物どうしの重なり、対象を撮れる位置があるか、の4点を確かめ、合格した配置だけを残します。手で直した配置は、次のコマンドで確かめます。不合格の配置は飛ばす前に利用者に相談します。

```bash
RCJP_REPO=~/erasers_ws/ib2/int-ball2_simulator/rcjp_space_2026 $L/.venv/bin/python $L/tools/new_stage.py --check $L/stages/competition_3_1.yaml
```

## 4. 起動する

```bash
$L/ib2 start 3_1
```

- 冷えるのを待つので2分以上かかります。Bash の `run_in_background` で動かし、終わりの通知を待ちます。
- CPU が45℃未満に冷えるまで待ち、下がらなければ起動しません。利用者の指示なしに `COOL` と `REST` は変えません。飛行中は90℃前後になります。
- Gazebo の画面は、CPU を空けるために閉じます。残すときは `--gui` を付けます。
- `NG:` で終わったときは、`$L/ib2 stop` のあと同じ設定で起動し直します。Gazebo がまれに起動の途中で固まるためです。3回続けて失敗したら、利用者に知らせます。
- 時間を比べる飛行では、先頭に `FRONT=0` を付けて正面カメラの映像配信を止めます。配信は CPU を0.2〜0.6コア使います。

失敗の原因を調べるときは、飛行の前に画像の記録を始めます。1回で8〜22 GB になります。

```bash
docker exec -d ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash; exec rosbag record -q -b 4096 -O /tmp/rec.bag /camera_main/image_raw /camera_left/image_raw /camera_right/image_raw /tf /tf_static"
```

## 5. 飛ばす

監視画面を開くときは、飛行の前に「作業用」の枠で開きます。

```bash
$T send-keys -t sub:sub './ib2 monitor' Enter
```

競技プログラムは開いた窓の「飛行の経過」の枠で動かします。利用者も同じ画面で経過を見られます。

```bash
$T send-keys -R -t ib2:run; $T clear-history -t ib2:run; $T send-keys -t ib2:run './ib2 run' Enter
```

終わるまで待ち、結果を読みます。1回の目安は6〜14分なので、これも `run_in_background` で動かします。

```bash
until $T capture-pane -p -S -500 -t ib2:run | grep -qE '次は ./ib2 stop|^NG:'; do sleep 5; done; $T capture-pane -p -S -60 -t ib2:run
```

- 1回の起動で飛ばせるのは1回です。
- 飛行中に別のコマンドを動かすときは、「作業用」の枠（`-t sub:sub`）に送ります。
- 飛行中に `tools/front.sh` を止めたりやり直したりしません。

## 6. 結果を確かめる

得点、接触、撮影の成否、見回しの有無、宇宙飛行士の位置のずれ、ログの異常、警告の種類と件数が出ます。記録は `$L/results/<月日_時刻_t試行_sステージ>/` に残ります。あとから見直すときは次を実行します。

```bash
python3 -I $L/tools/result.py $L/results/<回>
```

1回の結果なので、「この配置で1回成功した」とだけ報告します。

画像を記録したときは、止める前に取り出します。

```bash
C=ib2_simulator_rcjp2026; docker exec $C pkill -INT -f lib/rosbag/record; for _ in $(seq 60); do docker exec $C test -f /tmp/rec.bag && break; sleep 1; done; docker cp -q $C:/tmp/rec.bag $L/results/<回>/rec.bag
```

画像を見るときは時刻（シミュレーションの秒）を `rcjp_log` で選んで取り出します。

```bash
R=$L/results/<回>; docker run --rm --network none --cpus 2 --user $(id -u) -e HOME=/tmp -v $R:/r -v $K:/s:ro --entrypoint bash ib2_team:01 -c "source /opt/ros/noetic/setup.bash; python3 /s/dump_frames.py /r/rec.bag /r/frames main 60 90 1"
```

## 7. 止める

```bash
$L/ib2 stop
```

次の配置を飛ばすときも、毎回止めてから `$L/ib2 start` で起動し直します。

## 8. 後片付け

配置と飛行の記録は、結果を報告し、消してよいかを利用者に確かめてから消します。失敗を調べている間は残します。`$L/ib2 clean` は配置と記録を全部消すので、残すものがあるときは使わず、消すものだけを選んで消します。何を消したかと容量を報告します。

## これまでの失敗

| 起きたこと | 理由と対処 |
|---|---|
| 箱が撮れず、違う箱へ向かった | `ctb_2789` が壁に半分刺さり、撮影位置がなかった。検証で不合格になる。ルールの一覧にある箱なので、本番で出る可能性はある |
| 宇宙飛行士の位置が0.5 m 以上ずれた | `person_a` が2人目の位置で壁に触れていた。`person_b`、`c` も同じ位置で壁に触れる。どれも検証で不合格になる |
| 撮影に成功しても可搬対象の20点が入らなかった | 内部名が `coke`、表示名が `can` だった。採点は、報告された表示名を内部名と比べる。検証で不合格になる |
| ルールと人数が違った | ステージの番号と人数をそろえる |
| 2人の宇宙飛行士が同じ人になった | 公式の配置では別の人。生成では別の人だけを選ぶ。`--check` では不合格にせず表示する |

ダミーの食い込みは不合格にせず表示だけにします。`ctb_4678`、`ctb_2789`、`coke` が食い込みます。`coke` は公式の配置で撮影対象にも使われているため、対象にしても撮影位置があれば合格です。
