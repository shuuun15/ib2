#!/bin/bash
# フロントカメラの認識結果を RTSP で出し、窓に映す（開発用の表示。提出物には入れない）。右側のいちばん上の枠で動く。
# 使い方: front.sh          配信を始めて、窓を開く。Ctrl+C か、シミュレータの停止で終わる
#         front.sh window   映像の窓だけを開き直す
#         front.sh close    映像の窓だけを閉じる（監視画面を開くとき。配信は続ける）
#         front.sh stop     配信、窓、コンテナを残らず止める（stop.sh も呼ぶ）
# 環境変数: FRONT_FPS（映像の枚数/秒、既定 6）、FRONT_DETECT（認識の回数/秒、既定 2）、FRONT_WINDOW=0（窓を開かない）、
#           FRONT_IMAGE（認識のコードとモデルを使うイメージ）、FRONT_MASTER（ROS master。試験用）
# つながるのはこの PC の中からだけ（127.0.0.1）。飛行の計算が先に CPU を使えるように、割り当てを小さく、上限を低くしている
set -u
here=$(cd "$(dirname "$0")" && pwd)
CAM=ib2_front; RTSP=ib2_front_rtsp; URL=rtsp://127.0.0.1:8554/front
SERVER=bluenviron/mediamtx:1.23.0-ffmpeg@sha256:5eaaa67d61e2202458684c8b7da2c4f91f9536970a69db37858b3044a8b016d0

close() { pkill -f '^python3 /[^ ]*/front_window\.py rtsp://'; }
window() { close; setsid nice -n 10 python3 "$here/front_window.py" "$URL" >/dev/null 2>&1 9>&- & }
stop() { close; docker rm -f "$CAM" "$RTSP" >/dev/null 2>&1; }

case "${1:-run}" in
  window) window; exit ;;
  close) close; exit 0 ;;
  stop) stop; exit 0 ;;
  run) ;;
  *) echo "使い方: front.sh [window|close|stop]" >&2; exit 2 ;;
esac

# 認識には、競技用のイメージと学習したモデルが要る。どちらも公開していないので、なければ理由を出して終わる
IMG="${FRONT_IMAGE:-ib2_team:01}"
docker image inspect "$IMG" >/dev/null 2>&1 || { echo "NG: 競技用のイメージ $IMG がない。作り方は ercup2026 ブランチの docs/SETUP.md（FRONT_IMAGE で名前を指定できる）"; exit 1; }
docker run --rm --network none --entrypoint test "$IMG" -f /catkin_ws/src/rcjp_mission/data/objects.onnx || { echo "NG: $IMG に認識モデル objects.onnx がない"; exit 1; }
python3 -c 'import cv2' 2>/dev/null || { echo "ホストに python3-opencv がないので、映像の窓は開かない（配信は始める）"; FRONT_WINDOW=0; }

stop                                             # 前の回のものが残っていれば、片付けてから始める
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/ib2_front.lock"  # 前の回の front.sh の後片付けが、これから始めるものを消さないように、終わるのを待つ
flock -w 20 9 || { echo "NG: 前の front.sh が終わらない"; exit 1; }
trap stop EXIT; trap 'exit 1' HUP INT TERM
# 8554 は RTSP、8555 は監視画面のための HTTP（front_web.py）。下の認識のコンテナが、同じネットワークの中で待ち受ける
docker run -d --rm --name "$RTSP" -p 127.0.0.1:8554:8554 -p 127.0.0.1:8555:8555 --cpus 0.2 --cpu-shares "${FRONT_SHARES:-100}" --log-opt max-size=1m \
  -v "$here/front.yml:/mediamtx.yml:ro" "$SERVER" >/dev/null 9>&- || { echo "NG: RTSP サーバーを起動できない"; exit 1; }
[ "${FRONT_WINDOW:-1}" = 1 ] && window
# RTSP サーバーと同じネットワークに入れるので、画像の受け渡し（9000番）は外から見えない
docker run --rm --init --name "$CAM" --network "container:$RTSP" --cpus 0.6 --cpu-shares "${FRONT_SHARES:-100}" --log-driver none \
  -e ROS_MASTER_URI="${FRONT_MASTER:-http://172.17.0.1:11311}" -e TZ=JST-9 -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1 \
  -e FRONT_FPS="${FRONT_FPS:-6}" -e FRONT_DETECT="${FRONT_DETECT:-2}" -e FRONT_URL="$URL" -e FRONT_REOPEN="${here/#$HOME/\~}/front.sh window" \
  -v "$here/front_detect.py:/front_detect.py:ro" -v "$here/front_web.py:/front_web.py:ro" "$IMG" \
  bash -c 'source /catkin_ws/devel/setup.bash; export ROS_IP=$(hostname -I | cut -d " " -f1); exec python3 -u /front_detect.py' 9>&-
