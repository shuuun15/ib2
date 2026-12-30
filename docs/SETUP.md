# 競技プログラムを動かす手順

RoboCup@Space 2026 のシミュレータを自分の PC で用意し、このリポジトリの競技プログラムを動かすまでの手順です。シミュレータの仕組みの説明は[main ブランチの README](https://github.com/shuuun15/ib2/blob/main/README.md) にあります。

順番は、前提の確認、競技環境の準備、モデルの配置、提出用イメージの作成、シミュレータの起動、プログラムの実行です。

## 1. 前提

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

## 2. 競技環境を用意する

ここでは、競技環境のリポジトリの置き場所を `~/int-ball2_simulator/rcjp_space_2026` とします。別の場所にするときは、以降のコマンドのパスをすべて読み替えてください。

### 2-1. 競技環境のリポジトリを取得する

```bash
mkdir -p ~/int-ball2_simulator && git clone https://github.com/RoboCupAtSpaceJP/rcjp_space_2026.git ~/int-ball2_simulator/rcjp_space_2026
```

### 2-2. JAXA のシミュレータのイメージを取得する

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

### 2-3. 競技環境のイメージを作る

最後にエラーが出なければ成功です。`HOST_USER_PATH` にリポジトリの場所が入るので、必ずリポジトリの中で実行します。

```bash
cd ~/int-ball2_simulator/rcjp_space_2026 && mkdir -p shared_data_sim && docker build --build-arg HOST_USER_PATH="$(pwd)" -t ib2_simulator_rcjp2026:latest .
```

> **注意:** この `Dockerfile` は、ビルドの途中で GitHub から競技環境のリポジトリを取得します。イメージに入る採点プログラムや船内モデルは、手元のクローンではなく GitHub の内容です。また、Docker のビルドキャッシュが残っていると取得の段が実行されず、古い内容のままになります。更新を取り込むときは、`docker build` に `--no-cache` を付けて作り直します。

## 3. 画像認識モデルを置く

このリポジトリを取得します。

```bash
git clone -b ercup2026 https://github.com/shuuun15/ib2.git ~/ib2
```

画像認識モデルは公開していません。次の2つを用意して、`~/ib2/src/rcjp_mission/data/` に置きます。モデルがないと、イメージは作れても競技プログラムが起動しません。

| ファイル | 使いみち | 入力の大きさ | クラス（この順番） |
|---|---|---|---|
| `objects.onnx` | 撮影対象と宇宙飛行士を見つける | 480 px | astronaut、laptop、tape、coke、ctb、astrobee |
| `digits.onnx` | 箱の番号を読む | 320 px | 0〜9 |

手元のモデルは、YOLO11n をシミュレータの画像で追加学習し、ONNX に書き出したものです。自分で用意するときも、同じ形式にします。

`coke` は番号だけを残してあり、学習には使っていません。指示された物が `coke` のときは、学習していない物と同じように2眼カメラで探して撮ります。

## 4. 提出用のイメージを作る

`.env` の `TEAM_NO`（チーム番号）を確かめてから、イメージを作ります。GSE で選べるのは `01` から `05` までです。コードを変えたら作り直します。

```bash
cd ~/ib2 && docker compose --profile competition build competition
```

`docker images ib2_team` に、番号と同じタグのイメージが出れば成功です。

## 5. シミュレータを起動する

ターミナルを4つ使います。ターミナル2〜4のコマンドは実行したままになり、ログが流れ続けます。閉じるとそのプロセスも止まるので、開いたままにしておきます。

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

## 7. 競技プログラムを動かす

GSE の画面で、次を順に操作します。

1. 「Navigation」の「OK」を押し、確認画面でも「OK」を押す。
2. User Node に `user_node`、User Launch File に `user_node.launch`、User Container に `ib2_team:01`（`TEAM_NO` を変えたときはその番号）、User Logic に `1` を指定する。
3. User Container の「Start」、User Logic の「Start」の順に押す。機体がドックを出て、採点ウィンドウの得点が増えれば成功です。

GSE を使わずにコマンドで行うときは、同じ働きのサービスを順に呼びます。

```bash
docker exec ib2_simulator_rcjp2026 bash -c "source /opt/ros/noetic/setup.bash; source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash; rosservice call /platform_manager/set_operation_type 'type: {type: 1}'; sleep 5; rosservice call /platform_manager/user_node \"{command: 1, user: 'user_node', launch: 'user_node.launch', image: 'ib2_team:01'}\"; sleep 30; rosservice call /platform_manager/user_logic '{command: 1, logic: {id: 1}}'"
```

プログラムのログは `docker logs -f ib2_user` で見られます。`[mission] complete` が出れば、1回の競技は終わりです。

## 8. 終了する

1. ユーザーコンテナを起動した場合は、GSE の「Stop」で止めるか、次のコマンドで止めます。

   ```bash
   docker rm -f ib2_user
   ```

2. ターミナル2〜4で、それぞれ `Ctrl+C` を押します。
3. ターミナル1で、コンテナを止めます。

   ```bash
   cd ~/int-ball2_simulator/rcjp_space_2026 && env UID=$(id -u) PWD=$(pwd) docker compose down
   ```

## 9. うまくいかないとき

| 症状 | 確かめること・直し方 |
|---|---|
| ウィンドウが1つも出ない | ターミナル1で `xhost +local:docker` を実行したか確かめる。`echo $DISPLAY` が空なら、画面のあるターミナル（デスクトップ上の端末）で実行し直す |
| `docker compose up` で `ib2_simulator_rcjp2026:latest` が見つからない | 2-3 のビルドが終わっているか、`docker images` で確かめる |
| ROS のノードやサービスが見つからない、通信がおかしい | JAXA の `ib2_simulator` コンテナが動いていないか、`docker ps` で確かめる。動いていれば `docker stop ib2_simulator` で止める |
| GSE の画面が黒いまま | シミュレータを起動し、5-5 で再生すると表示が進む。GSE は `/clock` が流れるまで描画を待つ |
| `/clock` の時刻が進まない | 5-5 の再生をしたか確かめる |
| `rosnode info /ノード名` が成功するのに、ノードがない | `rosnode info` はノードがなくても成功を返す。有無は `rosnode list | grep -x /ノード名` で確かめる |
| `rostopic echo` で型が読めないと出る | 先に `source /home/nvidia/IB2/Int-Ball2_platform_simulator/devel/setup.bash` を実行する |
| 採点プログラムやユーザーコンテナがマスターにつながらない | `ip addr show docker0` で、アドレスが 172.17.0.1 か確かめる。違うと、つなぎ先が固定のため通信できない |
| リポジトリを移したら共有フォルダが働かない | 2-3 でイメージを作り直す（場所がイメージに書き込まれているため） |
| 途中からやり直したい | 8章の手順で止めてから、5章を最初から行う |

## 参考リンク

- [RoboCupAtSpaceJP/rcjp_space_2026](https://github.com/RoboCupAtSpaceJP/rcjp_space_2026): 競技環境（船内モデル、障害物、採点プログラム）
- [jaxa/int-ball2_simulator_docker](https://github.com/jaxa/int-ball2_simulator_docker): JAXA のシミュレータの Docker 環境
- [jaxa/int-ball2_platform_works](https://github.com/jaxa/int-ball2_platform_works): ユーザープログラムのサンプルとテンプレート
- [RoboCup@Space 2026 の公式ページ](https://robocupatspacejp.github.io/years/2026.html)
