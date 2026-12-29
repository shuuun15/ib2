---
name: rcjp-space-fly
description: RoboCup@Space（Int-Ball2）のシミュレータで競技の飛行をするとき。「シミュレータで飛ばして」「新しい配置で飛行して」「配置を作って確かめて」と頼まれたときに使う。環境を起動するだけなら rcjp-space-launch を使う。
---

# 新しい配置を作って飛ばす

本番の配置は公開されないので、飛ばすたびに新しい配置を作ります。順番は空きの確認、配置の生成と検証、飛行、結果の確認、後片付けです。公開の設定や同じ配置で飛ばすように頼まれたときは、生成を省きます。

シェルの変数は呼び出しをまたいで残らないので、使うコマンドの中で次の2つを定義します。

```bash
W=~/claude_ws/ib2/2026-12-24_obstacle-avoidance-design   # 起動と飛行の道具、記録の置き場所
K=~/.claude/skills/rcjp-space-fly/scripts
```

## 1. 使ってよいかを確かめる

`ListAgents` と `docker ps` を見ます。自分が起動していないコンテナが動いていれば、使ってよいかを利用者に聞きます。ほかのセッションもシミュレータを使います。

## 2. 版（イメージ）を決める

使うのは競技本番用の `ib2_team:01` だけです。コードを直したあとは、手元にコミットしてから `01` に上書きします（利用者の指示）。版ごとに名前を分けません。変更の記録はコミットに残し、イメージにはコミットの番号を付けます。

```bash
cd ~/erasers_ws/ib2 && git status --short   # 何も出なければ、コミットの番号と中身が一致する
docker build -f docker/Dockerfile --target competition --label org.opencontainers.image.revision=$(git rev-parse --short HEAD) -t ib2_team:01 .
docker inspect ib2_team:01 --format '{{index .Config.Labels "org.opencontainers.image.revision"}}'
```

## 3. 配置を作る

```bash
~/claude_ws/ib2/2026-12-24_photo-task/.venv/bin/python $K/new_stage.py --out $W/launch/extra --stage 2
```

- `--stage` を省くと1〜3から引きます。ステージ1、2、3の宇宙飛行士は0人、1人、2人です。
- 試行の番号は3以上を自動で選びます（1と2は公式の配置）。
- 公式の部品の名前だけを選びます。物と人の位置は `rules.yaml` で名前ごとに決まっています。
- 合格した配置だけが `competition_<試行>_<ステージ>.yaml` になり、最後に `six.sh` へ渡す `<試行>_<ステージ>` が出ます。
- 手で作った配置や直した配置は `--check <yaml>` で確かめます。不合格の配置は飛ばす前に利用者に相談します。

確かめるのは、名前と人数、対象と宇宙飛行士の壁への食い込み、物どうしの重なり、対象を撮れる位置があるか、の4点です。

## 4. 飛ばす

環境の起動から停止まで `six.sh` が行います。時間がかかるので、Bash の `run_in_background` で動かし、終わりの通知を待ちます。1回の目安は6〜14分です。

```bash
cd $W && EXTRA=$W/launch/extra REC=1 REC_TOPICS="/camera_main/image_raw /camera_left/image_raw /camera_right/image_raw /tf /tf_static" launch/six.sh ib2_team:01 runs/<名前>.log <試行>_<ステージ>
```

| 指定 | 意味 |
|---|---|
| `EXTRA` | 自作の配置のフォルダ。コンテナの中にだけ足す。公式のリポジトリは変えない |
| `REC=1`、`REC_TOPICS` | 画像を `rec.bag` に記録する。1回で8〜22 GB。失敗の原因を調べるのに要る |
| `GUI=1` | Gazebo の画面を残す。指定しなければ、CPU を空けるために閉じる |

- `six.sh` には1回に1つの配置を渡します。結果を見て次を決められます。
- **CPU は設定を変えるたびに45℃未満まで冷やします**（利用者の指示）。`start.sh` は2分休んでから最大8分待ち、下がらなければ起動しません。利用者の指示なしに `REST` と `COOL` は変えません。飛行中は90℃前後になります。
- 競技プログラムは起動する terminator の左窓で動きます。シミュレータが動いているあいだに別のコードを実行するときも、`$W/launch/left.sh '<コマンド>'` で左窓を使います。
- `six.sh` を `kill -STOP` で止めないでください。一時停止にならず、スクリプトごと終わって、記録の回収と停止が行われませんでした。

## 5. 結果を確かめる

```bash
python3 -I $K/result.py $W/runs/<月日_時刻_t試行_s段>
```

得点、接触、撮影の成否、見回しの有無、宇宙飛行士の位置のずれ、ログの異常、警告の種類と件数が出ます。1回の結果なので、「この配置で1回成功した」とだけ報告します。

画像を見るときは時刻（シミュレーションの秒）を `rcjp_log` で選んで取り出します。

```bash
R=$W/runs/<回>; docker run --rm --network none --cpus 2 --user $(id -u) -e HOME=/tmp -v $R:/r -v $K:/s:ro --entrypoint bash ib2_team:01 -c "source /opt/ros/noetic/setup.bash; python3 /s/dump_frames.py /r/rec.bag /r/frames main 60 90 1"
```

## 6. 後片付け

利用者の指示（2026-12-27）で、この手順で作った配置と飛行の記録は、結果を報告したあと確認なしで消してかまいません。

- 消すのは、今回作った `launch/extra/competition_*.yaml`、`runs/<回>/`（`rec.bag` と画像を含む）、`runs/<名前>.log` です。
- 失敗を調べている間は、調べ終わるまで残します。
- コード、`launch/` の道具、`data/`、ほかのセッションの記録は消しません。
- 何を消したかと容量を報告します。

## これまでの失敗

| 起きたこと | 理由と対処 |
|---|---|
| 箱が撮れず、違う箱へ向かった | `ctb_2789` が壁に半分刺さり、撮影位置がなかった。検証で不合格になる。ルールの一覧にある箱なので、本番で出る可能性はある |
| 宇宙飛行士の位置が0.5 m 以上ずれた | `person_a` が2人目の位置で壁に触れていた。`person_b`、`c` も同じ位置で壁に触れる。どれも検証で不合格になる |
| ルールと人数が違った | ステージの番号と人数をそろえる |

ダミーの食い込みは不合格にせず表示だけにします。`ctb_4678`、`ctb_2789`、`coke` が食い込みます。`coke` は公式の配置で撮影対象にも使われているため、対象にしても撮影位置があれば合格です。

## 必要なもの

- `~/claude_ws/ib2/2026-12-24_photo-task/.venv`（numpy、trimesh、scipy、yaml、collada）
- `$W/data/jpm.dae`（船内モデル）と `$W/launch/`
- 公式のリポジトリ `~/erasers_ws/ib2/int-ball2_simulator/rcjp_space_2026` と、製品のコード `~/erasers_ws/ib2`（`src/`、`docker/` など）
- 場所が違うときは、`RCJP_REPO`、`RCJP_CODE`、`RCJP_WORK` で指定します（`new_stage.py`）
