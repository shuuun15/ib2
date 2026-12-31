# RoboCup@Space 2026 のシミュレータの準備と仕組み

RoboCup@Space 2026 の競技環境を、自分の PC で起動するための手順書です。Int-Ball2 のシミュレータ（Gazebo と RViz）、地上局の画面（GSE）、自動採点プログラムを立ち上げ、シミュレーションを再生するところまでを扱います。

- 対象: 競技用のプログラムを作る前に、まず競技環境を動かしたい人
- 範囲外: ユーザープログラム（ロボットを動かすプログラム）の起動。`ib2` コマンドで行います（[README.md](README.md)）。`ib2` を使わない手順は、参考として7章に載せます。
- 動作を確かめた環境: Ubuntu 22.04.5、NVIDIA GeForce GTX 1080 Ti、2026年12月18日

## 目次

1. [システムの仕組み](#1-システムの仕組み)
2. [前提](#2-前提)
3. [最初の1回だけ行う準備](#3-最初の1回だけ行う準備)
4. [`ib2` コマンドで使うものを用意する](#4-ib2-コマンドで使うものを用意する)
5. [`ib2` を使わずに起動する](#5-ib2-を使わずに起動する)
6. [起動を確かめる](#6-起動を確かめる)
7. [サンプルを動かす（参考）](#7-サンプルを動かす参考)
8. [終了する](#8-終了する)
9. [うまくいかないとき](#9-うまくいかないとき)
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

`ib2` コマンドと7章のサンプルで使います。5章の起動だけなら必須ではありません。JAXA の README は `platform_docker/template` から作りますが、ここではサンプルを動かすために `platform_docker/sample_tests` から作ります。

```bash
git clone -b noetic https://github.com/jaxa/int-ball2_platform_works.git ~/platform_works
cd ~/platform_works/platform_docker/sample_tests && docker build -t ib2_user:0.1 .
```

## 4. `ib2` コマンドで使うものを用意する

配置の作成から飛行の結果までを短いコマンドで行う `ib2` は、3章の環境のほかに次のものを使います。使い方は [README.md](README.md) にあります。

### 4-1. このリポジトリを取得する

```bash
git clone https://github.com/shuuun15/ib2.git ~/ib2-main
```

このあとのコマンドは `~/ib2-main` に取得したものとして書いています。別の場所に取得したときは置き換えてください。

### 4-2. 必要なソフトを入れる

```bash
sudo apt install terminator tmux python3-venv python3-opencv python3-gi gir1.2-wnck-3.0
```

`python3-opencv` は正面カメラの映像の窓に、`python3-gi` と `gir1.2-wnck-3.0` は起動した窓を前面に出すのに使います。この3つがなくても飛ばせます。

飛行の監視画面（`./ib2 monitor`）を使うときは、`google-chrome` か `chromium` も入れます。なくても飛ばせます。

### 4-3. 競技プログラムのイメージを作る

`ib2_team:01` という名前のイメージが要ります。作り方は [`ercup2026` ブランチの docs/SETUP.md](https://github.com/shuuun15/ib2/blob/ercup2026/docs/SETUP.md) の3章と4章にあります。画像認識モデル（`objects.onnx` と `digits.onnx`）は公開していないので、自分で用意します。

正面カメラの映像を出すために、最初の起動で RTSP サーバーのイメージ（約85 MB）も自動でダウンロードします。

### 4-4. 配置を作る環境を用意する

```bash
cd ~/ib2-main/launch && ./ib2 setup
```

`すべてそろっている` と出れば成功です。足りないものがあれば、`NG:` の行に用意のしかたが出ます。3-1 と違う場所に競技環境を置いたときは、`RCJP_REPO=<置いた場所> ./ib2 setup` と打ちます。場所は `data/repo` に残るので、次からは指定が要りません。

### 4-5. 未知の物体の3Dモデルを入れる（任意）

配置には、競技プログラムが学習していない物（カメラ、懐中電灯、コーラの缶）を混ぜます。カメラと懐中電灯の3Dモデルは、このリポジトリに入れていません。入れないときは、未知の物体はコーラの缶だけになります。

カメラの3Dモデルは競技環境のリポジトリの履歴に残っているので、そこから取り出します。

```bash
cd ~/ib2-main/launch && mkdir -p models/Analog_Camera && for f in Camara_Analogica.obj Camara_Analogica.mtl AccesoriosDiffuse.png CuerpoDiffuse.png LensDiffuse.png model.sdf; do git -C ~/int-ball2_simulator/rcjp_space_2026 show 2dc8dba:score_manager/models/portable_objects/meshes/96-camara-analogica_byquuimey/$f > models/Analog_Camera/$f; done && sed -i 's#96-camara-analogica_byquuimey#Analog_Camera#' models/Analog_Camera/model.sdf
```

懐中電灯は Google Scanned Objects の [HeavyDuty_Flashlight](https://app.gazebosim.org/GoogleResearch/fuel/models/HeavyDuty_Flashlight)（CC BY 4.0）を使います。

```bash
cd ~/ib2-main/launch && mkdir -p models/HeavyDuty_Flashlight && curl -fL -o /tmp/flashlight.zip https://fuel.gazebosim.org/1.0/GoogleResearch/models/HeavyDuty_Flashlight.zip && unzip -q /tmp/flashlight.zip -d models/HeavyDuty_Flashlight
```

大きさと向きの設定は競技環境のノートPCのものを写します。

```bash
cd ~/ib2-main/launch && sed 's/Travel_Mate_P_series_Notebook/HeavyDuty_Flashlight/g' ~/int-ball2_simulator/rcjp_space_2026/score_manager/models/portable_objects/meshes/Travel_Mate_P_series_Notebook/model.sdf > models/HeavyDuty_Flashlight/model.sdf
```

`./ib2 check` を実行し、`3Dモデル … がない` の行が出なければ成功です。

## 5. `ib2` を使わずに起動する

`./ib2 start` は、この章の手順をまとめて行います。1つずつ起動して確かめたいときは、次のとおりに進めます。

起動にはターミナルを4つ使います。7章でプログラムを動かすときは、そのログ用にもう1つ（ターミナル5）使います。ターミナル2〜4のコマンドは実行したままになり、ログが流れ続けます。閉じるとそのプロセスも止まるので、開いたままにしておきます。

> **注意:** ROS マスターはターミナル2の GSE と一緒に起動します。ターミナル2を `Ctrl+C` で止めたり閉じたりするとマスターも止まり、ほかのすべてのプロセスが通信できなくなります。

### 5-1. ターミナル1: コンテナを起動する

`xhost` で、コンテナから画面への表示を許可します。`UID` と `PWD` は Docker Compose の設定ファイルで使う値です。`UID` は bash では読み取り専用の変数で環境変数としても渡されないため、`env` を使って明示的に渡します。

```bash
cd ~/int-ball2_simulator/rcjp_space_2026 && mkdir -p shared_data_sim && xhost +local:docker && env UID=$(id -u) PWD=$(pwd) docker compose up -d
```

`docker ps` の一覧に `ib2_simulator_rcjp2026` が出れば成功です。

### 5-2. ターミナル2: GSE を起動する

```bash
docker exec -it ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && source /home/nvidia/IB2/Int-Ball2_platform_gse/devel/setup.bash && roslaunch platform_gui bringup.launch"
```

GSE のウィンドウが開きます。シミュレータを起動するまでは、画面が黒いままのことがあります。

### 5-3. ターミナル3: シミュレータを起動する

ターミナル2の GSE が立ち上がってから実行します。

```bash
docker exec -it ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash && rosrun platform_sim_tools simulator_bringup.sh"
```

Gazebo と RViz のウィンドウが開けば成功です。開くまで1分ほどかかることがあります。

### 5-4. ターミナル4: 採点プログラムを起動する

Gazebo と RViz が開いてから実行します。`team`、`trial`、`stage` は採点の設定です。`trial` は 1 か 2、`stage` は 1〜3 です。`stage` で、配置される宇宙飛行士の人数（0〜2人）が変わります。

```bash
docker exec -it ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash && roslaunch score_manager score_manager.launch team:=test trial:=1 stage:=1"
```

採点ウィンドウ（0点/200点）が開けば成功です。

### 5-5. ターミナル1: シミュレーションを再生する

Gazebo は一時停止の状態で起動します。次のどちらかで再生します。

- Gazebo のウィンドウ下部の「▶」を押す。
- ターミナル1で次のコマンドを実行する。

```bash
docker exec ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash && rosservice call /gazebo/unpause_physics"
```

ここまでで起動は完了です。

## 6. 起動を確かめる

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

## 7. サンプルを動かす（参考）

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

## 8. 終了する

1. ユーザーコンテナを起動した場合は、GSE の「Stop」で止めるか、次のコマンドで止めます。

   ```bash
   docker rm -f ib2_user
   ```

2. ターミナル2〜4で、それぞれ `Ctrl+C` を押します。ターミナル5は、ユーザーコンテナが止まると自然に終わります。
3. ターミナル1で、コンテナを止めます。

   ```bash
   cd ~/int-ball2_simulator/rcjp_space_2026 && env UID=$(id -u) PWD=$(pwd) docker compose down
   ```

## 9. うまくいかないとき

| 症状 | 確かめること・直し方 |
|---|---|
| ウィンドウが1つも出ない | ターミナル1で `xhost +local:docker` を実行したか確かめる。`echo $DISPLAY` が空なら、画面のあるターミナル（デスクトップ上の端末）で実行し直す |
| `docker compose up` で `ib2_simulator_rcjp2026:latest` が見つからない | 3-3 のビルドが終わっているか、`docker images` で確かめる |
| ROS のノードやサービスが見つからない、通信がおかしい | JAXA の `ib2_simulator` コンテナが動いていないか、`docker ps` で確かめる。動いていれば `docker stop ib2_simulator` で止める |
| GSE の画面が黒いまま | シミュレータを起動し、5-5 で再生すると表示が進む。GSE は `/clock` が流れるまで描画を待つ |
| `/clock` の時刻が進まない | 5-5 の再生をしたか確かめる |
| `rosnode info /ノード名` が成功するのに、ノードがない | `rosnode info` はノードがなくても成功を返す。有無は `rosnode list | grep -x /ノード名` で確かめる |
| `rostopic echo` で型が読めないと出る | 先に `source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash` を実行する |
| 採点プログラムやユーザーコンテナがマスターにつながらない | `ip addr show docker0` で、アドレスが 172.17.0.1 か確かめる。違うと、つなぎ先が固定のため通信できない |
| リポジトリを移したら共有フォルダが働かない | 3-3 でイメージを作り直す（場所がイメージに書き込まれているため） |
| 途中からやり直したい | 8章の手順で止めてから、5章を最初から行う |

## 参考リンク

- [RoboCupAtSpaceJP/rcjp_space_2026](https://github.com/RoboCupAtSpaceJP/rcjp_space_2026): 競技環境（船内モデル、障害物、採点プログラム）
- [jaxa/int-ball2_simulator_docker](https://github.com/jaxa/int-ball2_simulator_docker): JAXA のシミュレータの Docker 環境
- [jaxa/int-ball2_platform_works](https://github.com/jaxa/int-ball2_platform_works): ユーザープログラムのサンプルとテンプレート
- [RoboCup@Space 2026 の公式ページ](https://robocupatspacejp.github.io/years/2026.html)
