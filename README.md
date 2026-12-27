# RoboCup@Space 2026 の競技プログラム

RoboCup@Space 2026 で Int-Ball2 を動かすプログラムと、提出用の Docker イメージを作る設定です。競技のプログラムは `src/rcjp_mission` です。

初めて動かすときは、[docs/SETUP.md](docs/SETUP.md) の手順に沿ってください。

| サービス | イメージ | 使いみち |
|---|---|---|
| `develop` | `ib2_user_dev:latest` | 開発用。`src/` をホストと共有するので、コードを変えてもイメージの作り直しは不要 |
| `competition` | `ib2_team:<TEAM_NO>` | 提出用。`src/` をイメージに入れる。GSE から起動する |

コマンドはすべてリポジトリの最上位で実行します。

## フォルダの中身

| 場所 | 中身 |
|---|---|
| `docs/SETUP.md` | シミュレータの準備からプログラムを動かすまでの手順 |
| `compose.yaml`、`.env`、`docker/` | イメージの作り方と設定 |
| `src/rcjp_mission/launch/` | 起動の設定。本体と見張りの2つのノードを起動する |
| `src/rcjp_mission/scripts/` | 本体のノード（`mission_node.py`）と、本体が落ちたときに機体を止める見張り（`guard_node.py`） |
| `src/rcjp_mission/src/rcjp_mission/` | 競技の手順、回避、撮影、画像の認識、機体の制御 |
| `src/rcjp_mission/data/` | 画像認識モデル（`objects.onnx`、`digits.onnx`）と、船内の壁のデータ（`wall.npy`、`clear.npz`） |
| `src/msgs/` | 通信に使うメッセージとサービスの定義（`ib2_msgs`、`platform_msgs`、`score_manager`） |

`objects.onnx` と `digits.onnx` はライセンス（AGPL-3.0）の都合で Git に入れていません。[GitHub Releases](https://github.com/shuuun15/ib2/releases/tag/models-v1) から取得して、イメージを作る前に `src/rcjp_mission/data/` に置きます（[手順](docs/SETUP.md#3-画像認識モデルを置く)）。

## 今できること

GSE の User Logic `1` を受けると、`/competition_start` を呼んでドックを出ます。宇宙飛行士をよけながら点検エリアまで飛び、指示された2つの対象を撮影してドックに戻ります。

飛行の記録はコンテナの中の `~/.ros/rcjp_log/` に残ります。

位置は TF の `dock_body` から見た `body` を使います。シミュレータではきぼうのモデルが時間とともに動き、`/sensor_fusion/navigation` はその動きを含まないため、数分で数十 cm ずれます。航法の値だけで動かすと、帰りにドックへ衝突します。TF は採点プログラムが判定に使う値と同じです。

## 開発する

`develop` を起動する

```bash
docker compose up -d develop
```

パッケージをビルドする（初回と、メッセージ定義や C++ を変えたとき）

```bash
docker compose exec develop bash -ic "catkin_make"
```

先にシミュレータを起動しておき、プログラムを起動する（Ctrl+C で止める）

```bash
docker compose exec develop bash -ic "roslaunch rcjp_mission mission.launch"
```

別のターミナルから開始の合図を送る（GSE の User Logic `1` と同じ。機体が動けばOK）

```bash
docker compose exec develop bash -ic "rostopic pub -1 /ib2_user/start platform_msgs/UserLogic 'id: 1'"
```

`package.xml` に依存を足したときは、`develop` を作り直す

```bash
docker compose up -d --build develop
```

## 提出用のイメージを作る

`.env` を先に確認します。

- `TEAM_NO`: チーム番号。今の `01` は仮の値です。GSE で選べるのは `01` から `05` までです。
- `USER_PACKAGE` と `USER_LAUNCH`: イメージが起動時に実行する launch ファイル

イメージを作る（コードを変えるたびに作り直す）

```bash
docker compose --profile competition build competition
```

GSE では User Node に `user_node`、User Launch File に `user_node.launch`、User Container に `ib2_team:01`、User Logic に `1` を指定します。

## 気を付ける点

- `develop` のプログラムと、GSE から起動したユーザーコンテナは、同時に動かさないでください。同じ名前のノードがぶつかります。
- 提出用イメージは起動時に `docker/fix_ros_hosts.py` を実行します。シミュレータ側のホスト名を引けないときに `/etc/hosts` へ足し、`/competition_start` などの呼び出しが失敗するのを防ぎます。
- `/competition_start` は、機体がドッキングエリアにいる間に呼びます。離れたあとに呼ぶと断られます。

## 元にしたもの

- `src/msgs/` の `ib2_msgs` と `platform_msgs`: [jaxa/int-ball2_platform_works](https://github.com/jaxa/int-ball2_platform_works) の `noetic` ブランチ（b24d134）。ライセンスは `LICENSE.int-ball2_platform_works`。このプログラムが使う型だけを残し、2つの `CMakeLists.txt` を書き直した
- 2サービスの構成とホスト名の補正: [trcp/erasers_ib2](https://github.com/trcp/erasers_ib2) を参考に書き直したもの
