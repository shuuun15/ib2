#!/bin/bash
# RoboCup@Space 2026 の競技環境を止める（ユーザーコンテナ ib2_user も含む）。
set -u
REPO="${RCJP_REPO:-$HOME/int-ball2_simulator/rcjp_space_2026}"
docker stop ib2_user >/dev/null 2>&1 && docker rm ib2_user >/dev/null 2>&1
cd "$REPO" && env UID="$(id -u)" PWD="$REPO" docker compose down
