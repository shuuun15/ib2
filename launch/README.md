# RoboCup@Space 2026 のシミュレータを起動する手順

RoboCup@Space 2026 の競技環境を、自分の PC で起動するための手順書です。Int-Ball2 のシミュレータ（Gazebo と RViz）、地上局の画面（GSE）、自動採点プログラムを立ち上げ、シミュレーションを再生するところまでを扱います。

- 対象: 競技用のプログラムを作る前に、まず競技環境を動かしたい人
- 範囲外: ユーザープログラム（ロボットを動かすプログラム）の起動。参考として6章に手順だけ載せます。
- 動作を確かめた環境: Ubuntu 22.04.5、NVIDIA GeForce GTX 1080 Ti、2026年12月18日（付録のスクリプトで起動して確認）

## 目次

1. [システムの仕組み](#1-システムの仕組み)
2. [前提](#2-前提)
3. [最初の1回だけ行う準備](#3-最初の1回だけ行う準備)
4. [起動する](#4-起動する)
5. [起動を確かめる](#5-起動を確かめる)
6. [サンプルを動かす（参考）](#6-サンプルを動かす参考)
7. [終了する](#7-終了する)
8. [うまくいかないとき](#8-うまくいかないとき)
9. [付録: 起動を自動化するスクリプト](#付録-起動を自動化するスクリプト)
10. [参考リンク](#参考リンク)

## 1. システムの仕組み

### 全体の構成

```text
ホスト PC（Ubuntu 22.04）
│
├─ X サーバー（画面）  ← Gazebo、RViz、GSE、採点のウィンドウがここに出る
│
└─ Docker
   └─ コンテナ ib2_simulator_rcjp2026（イメージ ib2_simulator_rcjp2026:latest）
      │  ネットワークはホストと共有（network_mode: host）
      │
      ├─ ROS 1 Noetic のマスター（roscore）  ← すべてのプロセスがここにつながる
      ├─ GSE（platform_gui）                  ← 地上局の画面。ロボットへの指令を出す
      ├─ シミュレータ（simulator_bringup.sh）
      │   ├─ Gazebo  ← ISS「きぼう」の船内と Int-Ball2 の物理計算
      │   ├─ RViz    ← ロボットの位置やセンサーの表示
      │   └─ platform_manager などの飛行ソフトウェア
      ├─ 採点プログラム（score_manager）  ← 位置や撮影を判定して得点を付ける
      │
      └─ （競技のとき）ユーザーコンテナ ib2_user:0.1 など
          ホストの Docker を通して、このコンテナの外に並んで起動される
          ホストのネットワークは共有せず、Docker のブリッジを通してマスターにつながる
```

### 部品ごとの役割

| 部品 | 役割 |
|---|---|
| Int-Ball2 | JAXA が開発した、ISS 船内を飛ぶカメラロボット。8つのプロペラで6方向に動く |
| Gazebo | 物理シミュレータ。無重力、空調の風、プロペラの力などを計算し、船内とロボットを3Dで表示する |
| RViz | ROS の可視化ツール。ロボットが推定した自分の位置やカメラの映像を表示する |
| GSE | Ground Support Equipment（地上支援装置）。地上の管制役として、航行の ON/OFF やユーザープログラムの起動を指示する画面 |
| platform_manager | ロボット側の管理役。GSE の指示を受けて、ユーザーコンテナを起動・停止する |
| score_manager | 自動採点プログラム。ロボットの位置や `/report_capture`（撮影の報告）を判定し、得点ウィンドウ（200点満点）に表示する |
| ユーザーコンテナ | 参加チームが作るロボットの制御プログラム。Docker イメージとして提出する |

### 通信の仕組み

すべてのプロセスは ROS 1 の仕組みで通信します。ROS では、1つのマスター（roscore）に各プロセス（ノード）が登録し、次の2つの方法でやり取りします。

- トピック: 一方的に流し続けるデータ。例: `/clock`（シミュレーションの時刻）、`/competition/remaining_time`（残り時間）
- サービス: 1回ごとの問い合わせと返事。例: `/competition_start`（競技開始と指示文の取得）、`/gazebo/unpause_physics`（物理計算の再開）

コンテナはホストとネットワークを共有するので、ホストの側からも `docker exec` でコンテナに入れば、同じ ROS マスターにつながります。

### イメージの成り立ち

競技環境のイメージは次の3段で作られています。

```text
ghcr.io/jaxa/ib2_simulator:latest       JAXA 公式のシミュレータ（Gazebo、RViz、GSE、飛行ソフトウェア）
  └─ ib2_simulator:latest               上の名前を付け直したもの
      └─ ib2_simulator_rcjp2026:latest  競技用の船内モデル、障害物、採点プログラムを追加したもの（ビルドのときに GitHub から取得）
```

`ib2_simulator_rcjp2026:latest` を作るとき、リポジトリの場所（`HOST_USER_PATH`）がイメージの中に書き込まれます。この場所はユーザーコンテナとファイルを受け渡すための共有フォルダ `shared_data_sim` の位置として使われます。そのため、ビルドしたあとにリポジトリを別の場所へ移すと、共有フォルダが正しく働きません。移したときはイメージを作り直します。

### 起動の順番と理由

| 順番 | 起動するもの | 理由 |
|---|---|---|
| 1 | コンテナ | 以降のプロセスはすべてコンテナの中で動く |
| 2 | GSE | `roslaunch` はマスターがなければ自分で立ち上げるので、最初に起動した GSE がマスターも立ち上げる。JAXA の公式手順もこの順番 |
| 3 | シミュレータ | GSE が立ち上げたマスターにつながる |
| 4 | 採点プログラム | Gazebo、RViz、platform_manager がそろってから起動する |
| 5 | 物理計算の再開（unpause） | Gazebo は一時停止の状態で起動するため、再開しないと時刻（`/clock`）が進まない |

## 2. 前提

- Ubuntu 22.04（デスクトップ環境があり、画面に GUI を表示できること）
- Docker Engine と Docker Compose プラグイン（`docker compose version` が通ること）
- `sudo` なしで `docker` を実行できること（`docker` グループへの所属）
- 空きディスク: 数十 GB（イメージだけで合計約 26 GB。JAXA のイメージ約 23 GB に、競技用の追加分と約 3 GB のユーザーイメージが加わる）
- インターネット接続（イメージの取得とビルドに使う）
- Docker のブリッジ `docker0` のアドレスが 172.17.0.1 であること（`ip addr show docker0` で確かめる）。採点プログラムがこの値に固定でマスターへつなぐため。ユーザーコンテナのつなぎ先もこの値と考えられるが、確かめていない。通常はこの値になるが、172.17 の帯が社内 LAN や VPN と重なると、別の値になることがある
- `docker-compose.yml` の GPU 設定はコメントのまま使えます。動作を確かめた環境も、GPU 設定はコメントのまま使いました。GPU を積んでいない PC では確かめていません。

Docker を `sudo` なしで使えるようにするには、次を実行してからログインし直します。

```bash
sudo usermod -aG docker $USER
```

> **注意:** JAXA の `int-ball2_simulator_docker` で起動する `ib2_simulator` コンテナも、ホストのネットワークを共有します。この手順の競技環境と同時に動かすと ROS の通信がぶつかるので、先に `docker stop ib2_simulator` で止めてください。

## 3. 最初の1回だけ行う準備

ここでは、リポジトリの置き場所を `~/int-ball2_simulator/rcjp_space_2026` とします。別の場所にするときは、以降のコマンドのパスをすべて読み替えてください。

### 3-1. 競技環境のリポジトリを取得する

```bash
mkdir -p ~/int-ball2_simulator && git clone https://github.com/RoboCupAtSpaceJP/rcjp_space_2026.git ~/int-ball2_simulator/rcjp_space_2026
```

### 3-2. JAXA のシミュレータのイメージを取得する

競技環境の `Dockerfile` は、`ib2_simulator:latest` という名前のイメージをもとに競技用のイメージを作ります。そのため、ビルド済みのイメージを取得して、この名前を付けます。

```bash
docker pull ghcr.io/jaxa/ib2_simulator:latest && docker tag ghcr.io/jaxa/ib2_simulator:latest ib2_simulator:latest
```

<details>
<summary>別案: ソースからビルドする（Qt アカウントが必要。60分以上かかることがある）</summary>

JAXA の README の手順です。`your.email@example.com` と `your_password` は自分の Qt アカウントの情報に置き換えます。パスワードがシェルの履歴に残る点に注意してください。

```bash
git clone -b noetic https://github.com/jaxa/int-ball2_simulator_docker.git ~/int-ball2_simulator/int-ball2_simulator_docker
cd ~/int-ball2_simulator/int-ball2_simulator_docker && mkdir -p shared_data_sim && docker build --build-arg HOST_USER_PATH="$(pwd)" --build-arg QT_EMAIL=your.email@example.com --build-arg QT_PASSWORD=your_password -t ib2_simulator:latest .
```

</details>

### 3-3. 競技環境のイメージを作る

最後にエラーが出なければ成功です。`HOST_USER_PATH` にリポジトリの場所が入るので、必ずリポジトリの中で実行します。

```bash
cd ~/int-ball2_simulator/rcjp_space_2026 && mkdir -p shared_data_sim && docker build --build-arg HOST_USER_PATH="$(pwd)" -t ib2_simulator_rcjp2026:latest .
```

> **注意:** この `Dockerfile` は、ビルドの途中で GitHub から競技環境のリポジトリを取得します。イメージに入る採点プログラムや船内モデルは、手元のクローンではなく GitHub の内容です。また、Docker のビルドキャッシュが残っていると取得の段が実行されず、古い内容のままになります。更新を取り込むときは、`docker build` に `--no-cache` を付けて作り直します。

### 3-4. サンプルのユーザーイメージを作る

6章のサンプルと付録のスクリプトで使います。4章までの起動だけなら必須ではありません。JAXA の README は `platform_docker/template` から作りますが、ここではサンプルを動かすために `platform_docker/sample_tests` から作ります。

```bash
git clone -b noetic https://github.com/jaxa/int-ball2_platform_works.git ~/platform_works
cd ~/platform_works/platform_docker/sample_tests && docker build -t ib2_user:0.1 .
```

## 4. 起動する

起動にはターミナルを4つ使います。6章でプログラムを動かすときは、そのログ用にもう1つ（ターミナル5）使います。ターミナル2〜4のコマンドは実行したままになり、ログが流れ続けます。閉じるとそのプロセスも止まるので、開いたままにしておきます。

> **注意:** ROS マスターはターミナル2の GSE と一緒に起動します。ターミナル2を `Ctrl+C` で止めたり閉じたりするとマスターも止まり、ほかのすべてのプロセスが通信できなくなります。

### 4-1. ターミナル1: コンテナを起動する

`xhost` で、コンテナから画面への表示を許可します。`UID` と `PWD` は Docker Compose の設定ファイルで使う値です。`UID` は bash では読み取り専用の変数で環境変数としても渡されないため、`env` を使って明示的に渡します。

```bash
cd ~/int-ball2_simulator/rcjp_space_2026 && mkdir -p shared_data_sim && xhost +local:docker && env UID=$(id -u) PWD=$(pwd) docker compose up -d
```

`docker ps` の一覧に `ib2_simulator_rcjp2026` が出れば成功です。

### 4-2. ターミナル2: GSE を起動する

```bash
docker exec -it ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && source /home/nvidia/IB2/Int-Ball2_platform_gse/devel/setup.bash && roslaunch platform_gui bringup.launch"
```

GSE のウィンドウが開きます。シミュレータを起動するまでは、画面が黒いままのことがあります。

### 4-3. ターミナル3: シミュレータを起動する

ターミナル2の GSE が立ち上がってから実行します。

```bash
docker exec -it ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash && rosrun platform_sim_tools simulator_bringup.sh"
```

Gazebo と RViz のウィンドウが開けば成功です。開くまで1分ほどかかることがあります。

### 4-4. ターミナル4: 採点プログラムを起動する

Gazebo と RViz が開いてから実行します。`team`、`trial`、`stage` は採点の設定です。`trial` は 1 か 2、`stage` は 1〜3 です。`stage` で、配置される宇宙飛行士の人数（0〜2人）が変わります。

```bash
docker exec -it ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash && roslaunch score_manager score_manager.launch team:=test trial:=1 stage:=1"
```

採点ウィンドウ（0点/200点）が開けば成功です。

### 4-5. ターミナル1: シミュレーションを再生する

Gazebo は一時停止の状態で起動します。次のどちらかで再生します。

- Gazebo のウィンドウ下部の「▶」を押す。
- ターミナル1で次のコマンドを実行する。

```bash
docker exec ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && rosservice call /gazebo/unpause_physics"
```

ここまでで起動は完了です。

## 5. 起動を確かめる

次の3点を確かめます。

1. Gazebo、RViz、GSE、採点ウィンドウ（0点/200点）の4つが画面に出ている。
2. 主なノードがそろっている。次のコマンドの出力に `/gazebo`、`/rviz`、`/platform_gui`、`/platform_manager`、`/score_manager_node` が含まれる。

   ```bash
   docker exec ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && rosnode list"
   ```

3. シミュレーションの時刻が進んでいる。次のコマンドを2回実行し、`secs` の値が増えていれば再生できています。

   ```bash
   docker exec ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && timeout 5 rostopic echo -n1 /clock"
   ```

## 6. サンプルを動かす（参考）

この手順書の範囲外ですが、続けてロボットを動かすときの手順を載せます。3-4 の `ib2_user:0.1` が必要です。

GSE の画面で、次を順に操作します。

1. 「Navigation」の「OK」を押し、確認画面でも「OK」を押す。
2. User Node に `user_node`、User Launch File に `user_node.launch`、User Container に `ib2_user:0.1`、User Logic に `1` を指定する。
3. User Container の「Start」、User Logic の「Start」の順に押す。Int-Ball2 が動けば成功です。

GSE を使わずにコマンドで行うときは、同じ働きのサービスを順に呼びます。

```bash
docker exec ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash; source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash; rosservice call /platform_manager/set_operation_type 'type: {type: 1}'; sleep 5; rosservice call /platform_manager/user_node \"{command: 1, user: 'user_node', launch: 'user_node.launch', image: 'ib2_user:0.1'}\"; sleep 8; rosservice call /platform_manager/user_logic '{command: 1, logic: {id: 1}}'"
```

### ターミナル5: ユーザープログラムのログを見る

ユーザープログラムのログはターミナル2〜4には出ません。User Container の「Start」を押したあと（コマンドで行ったときは、上のコマンドを実行したあと）に、新しいターミナルで次を実行します。`ib2_user` コンテナができる前に実行すると、エラーになって終わります。

```bash
docker logs -f ib2_user
```

3-4 で作ったサンプルのイメージは、このままではログが1行も出ません。Python が出力をすぐに書き出さず、ためておくためです。ログを見るときは、次を実行してイメージを作り直します。自分のイメージを作るときも、`Dockerfile` に `ENV PYTHONUNBUFFERED=1` を足してください。

```bash
printf 'FROM ib2_user:0.1\nENV PYTHONUNBUFFERED=1\n' | docker build -t ib2_user:0.1 -
```

> サンプルのプログラムは、採点を始めるサービス `/competition_start` を呼びません。そのため、ロボットが動いても採点ウィンドウの得点は増えません。

## 7. 終了する

1. ユーザーコンテナを起動した場合は、GSE の「Stop」で止めるか、次のコマンドで止めます。

   ```bash
   docker rm -f ib2_user
   ```

2. ターミナル2〜4で、それぞれ `Ctrl+C` を押します。ターミナル5は、ユーザーコンテナが止まると自然に終わります。
3. ターミナル1で、コンテナを止めます。

   ```bash
   cd ~/int-ball2_simulator/rcjp_space_2026 && env UID=$(id -u) PWD=$(pwd) docker compose down
   ```

## 8. うまくいかないとき

| 症状 | 確かめること・直し方 |
|---|---|
| ウィンドウが1つも出ない | ターミナル1で `xhost +local:docker` を実行したか確かめる。`echo $DISPLAY` が空なら、画面のあるターミナル（デスクトップ上の端末）で実行し直す |
| `docker compose up` で `ib2_simulator_rcjp2026:latest` が見つからない | 3-3 のビルドが終わっているか、`docker images` で確かめる |
| ROS のノードやサービスが見つからない、通信がおかしい | JAXA の `ib2_simulator` コンテナが動いていないか、`docker ps` で確かめる。動いていれば `docker stop ib2_simulator` で止める |
| GSE の画面が黒いまま | シミュレータを起動し、4-5 で再生すると表示が進む。GSE は `/clock` が流れるまで描画を待つ |
| `/clock` の時刻が進まない | 4-5 の再生をしたか確かめる |
| `rosnode info /ノード名` が成功するのに、ノードがない | `rosnode info` はノードがなくても成功を返す。有無は `rosnode list | grep -x /ノード名` で確かめる |
| `rostopic echo` で型が読めないと出る | 先に `source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash` を実行する |
| 採点プログラムやユーザーコンテナがマスターにつながらない | `ip addr show docker0` で、アドレスが 172.17.0.1 か確かめる。違うと、つなぎ先が固定のため通信できない |
| リポジトリを移したら共有フォルダが働かない | 3-3 でイメージを作り直す（場所がイメージに書き込まれているため） |
| 途中からやり直したい | 7章の手順で止めてから、4章を最初から行う |

## 付録: 起動を自動化するスクリプト

4章の手順を1つのコマンドで行うスクリプトです。terminator の1つの窓を5つに分け、左に上から作業用のシェルとユーザープログラムのログ、右に上から GSE、シミュレータ、採点のプロセスを出します。ログのペインは `ib2_user` コンテナができるまで待つので、操作は要りません。

```text
┌──────────────────────┬──────────────────┐
│                      │ GSE              │
│ 作業用のシェル       ├──────────────────┤
│                      │ シミュレータ     │
├──────────────────────┤                  │
│ ユーザープログラムの ├──────────────────┤
│ ログ                 │ 採点             │
└──────────────────────┴──────────────────┘
```各ペインは前のプロセスが立ち上がるのを待ってから起動するので、起動の順番を気にする必要がありません。

| ファイル | 役割 |
|---|---|
| `scripts/start.sh` | Docker とコンテナの起動、terminator の窓の作成、各プロセスの起動の確認、シミュレーションの再生 |
| `scripts/pane.sh` | 各ペインで動かすプロセス。前のプロセスを待ってから、コンテナの中でコマンドを実行する |
| `scripts/pane.bashrc` | 各ペインのシェルの設定。起動コマンドを履歴に入れてから実行し、↑ キーで再起動できるようにする |
| `scripts/raise_terminator.py` | terminator の窓を前面に出す。あとから開く Gazebo のウィンドウの背面に隠れるため |
| `scripts/stop.sh` | ユーザーコンテナ `ib2_user` も含めて止める |

### 追加の前提

- `sudo apt install terminator` で terminator を入れておく。
- `raise_terminator.py` は `python3-gi` と `gir1.2-wnck-3.0` を使います。なくても起動はでき、窓が前面に出ないだけです。
- `start.sh` は、3-3 と 3-4 の2つのイメージ（`ib2_simulator_rcjp2026:latest` と `ib2_user:0.1`）がないと止まります。

### 使い方

このリポジトリを clone したときは、`launch/` に移動してから実行します。ファイルを手で作るときは、5つを `scripts/` フォルダに置き、その1つ上のフォルダで実行します。どちらの場合も、実行権限を付けてから実行します。リポジトリが `~/int-ball2_simulator/rcjp_space_2026` 以外にあるときは、`RCJP_REPO` で場所を指定します。

```bash
chmod +x scripts/*.sh scripts/raise_terminator.py && ./scripts/start.sh
```

採点の設定を変えるときは、`TEAM`、`TRIAL`、`STAGE`（既定は `test`、`1`、`1`）を前に付けます。

```bash
TEAM=test TRIAL=1 STAGE=2 ./scripts/start.sh
```

最後に「完了: ここまでが『サンプルを動かす手前』」と出れば成功です。途中で止まったときは、`NG:` で始まる行に理由が出ます。すでに起動しているときは、足りないものだけを起動し、窓は開きません。

#### 止めたペインを再起動する

`Ctrl+C` などでプロセスが止まると、そのペインはホストのシェルに戻ります。↑ キーを押すと起動コマンドが出るので、Enter で再起動します。`start.sh` をやり直す必要はありません。

```text
[score] 終了しました。再起動: ↑ キーで起動コマンドを出して Enter
$ TEAM=test TRIAL=1 STAGE=1 /（スクリプトの場所）/scripts/pane.sh score    ← ↑ で出る
```

ほかのプロセスが依存しているものを止めたときは、依存する側も止めてから再起動します。

| 止めたもの | 一緒に止めるもの | 理由 |
|---|---|---|
| 採点 | なし | ほかのプロセスは採点に依存しない |
| シミュレータ | 採点 | 採点プログラムが配置した宇宙飛行士や物体が、Gazebo と一緒に消えるため |
| GSE | シミュレータ、採点 | ROS マスターも一緒に止まるため |

- 先に該当するペインをすべて `Ctrl+C` で止め、それから各ペインで ↑ と Enter を押します。前のプロセスを待ってから起動するので、押す順番は自由です。
- 採点プログラムがそろうと、シミュレーションは自動で再生されます。Gazebo を自分で一時停止していたときも、採点を再起動すると再生に戻ります。
- 採点は、↑ で出したコマンドの `STAGE` などを書き換えてから Enter を押すと、設定を変えて再起動できます。
- 作業用のペインは、`Ctrl+C` ではコンテナ内のシェルが続きます。`exit` で抜けたあとは、同じように ↑ で入り直せます。
- 止まるまで20秒ほどかかることがあります。「終了しました」と出るまで待ちます。

#### すべて止める

止めるときは次を実行します。terminator の窓は残るので、自分で閉じます。

```bash
./scripts/stop.sh
```

### スクリプトの全文

<details>
<summary>scripts/start.sh</summary>

```bash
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
```

</details>

<details>
<summary>scripts/pane.sh</summary>

```bash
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
```

</details>

<details>
<summary>scripts/pane.bashrc</summary>

```bash
# terminator の各ペインで動くシェルの設定（start.sh が bash --rcfile で読み込む）。
# 起動コマンドを履歴に入れてから実行するので、Ctrl+C などで止まったあとは「↑ → Enter」で再起動できる。
# 環境変数: PANE_ROLE（gse|sim|score|work|log）, TEAM, TRIAL, STAGE
[ -f ~/.bashrc ] && . ~/.bashrc

printf -v PANE_CMD '%q %q' "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/pane.sh" "$PANE_ROLE"
# 採点は、↑ で呼び出してから STAGE などを書き換えられるように、設定もコマンドに含める
[ "$PANE_ROLE" = score ] && printf -v PANE_CMD 'TEAM=%q TRIAL=%q STAGE=%q %s' "${TEAM:-test}" "${TRIAL:-1}" "${STAGE:-1}" "$PANE_CMD"
unset PANE_ROLE TEAM TRIAL STAGE

# 履歴ファイルはこの設定のあとに読み込まれる。↑ の1回目に起動コマンドを出すため、最初のプロンプトの直前に履歴へ入れる
PANE_PROMPT_COMMAND=("${PROMPT_COMMAND[@]}")
PROMPT_COMMAND=pane_first_run
pane_first_run() {
  local cmd="$PANE_CMD"
  PROMPT_COMMAND=("${PANE_PROMPT_COMMAND[@]}")
  unset PANE_CMD PANE_PROMPT_COMMAND
  unset -f pane_first_run
  history -s -- "$cmd"
  echo "\$ $cmd"
  eval "$cmd"
}
```

</details>

<details>
<summary>scripts/raise_terminator.py</summary>

```python
#!/usr/bin/python3
"""terminator の窓を前面に出す（あとから開いた Gazebo の全画面ウィンドウの背面に隠れるため）。"""
import time
import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Wnck", "3.0")
from gi.repository import Gtk, Wnck

screen = Wnck.Screen.get_default()
screen.force_update()
targets = [w for w in screen.get_windows()
           if (w.get_class_group_name() or "").lower() == "terminator"
           and w.get_window_type() == Wnck.WindowType.NORMAL]
for w in targets:
    w.activate(int(time.time()))
print("raised" if targets else "terminator の窓が見つからない", len(targets))
```

</details>

<details>
<summary>scripts/stop.sh</summary>

```bash
#!/bin/bash
# RoboCup@Space 2026 の競技環境を止める（ユーザーコンテナ ib2_user も含む）。
set -u
REPO="${RCJP_REPO:-$HOME/int-ball2_simulator/rcjp_space_2026}"
docker stop ib2_user >/dev/null 2>&1 && docker rm ib2_user >/dev/null 2>&1
cd "$REPO" && env UID="$(id -u)" PWD="$REPO" docker compose down
```

</details>

## 参考リンク

- [RoboCupAtSpaceJP/rcjp_space_2026](https://github.com/RoboCupAtSpaceJP/rcjp_space_2026): 競技環境（船内モデル、障害物、採点プログラム）
- [jaxa/int-ball2_simulator_docker](https://github.com/jaxa/int-ball2_simulator_docker): JAXA のシミュレータの Docker 環境
- [jaxa/int-ball2_platform_works](https://github.com/jaxa/int-ball2_platform_works): ユーザープログラムのサンプルとテンプレート
- [RoboCup@Space 2026 の公式ページ](https://robocupatspacejp.github.io/years/2026.html)
