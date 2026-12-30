#!/bin/bash
# RoboCup@Space 2026 の競技環境を止める（ユーザーコンテナ ib2_user も含む）。
set -u
"$(dirname "$0")/front.sh" stop              # フロントカメラの配信、映像の窓、そのコンテナ
REPO="${RCJP_REPO:?ib2 コマンドから使う（./ib2 stop）}"
docker stop ib2_user >/dev/null 2>&1 && docker rm ib2_user >/dev/null 2>&1
cd "$REPO" && env UID="$(id -u)" PWD="$REPO" docker compose down
