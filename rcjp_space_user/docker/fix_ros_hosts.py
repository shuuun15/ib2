#!/usr/bin/env python3
"""名前を引けない ROS ノードのホスト名を、このコンテナの /etc/hosts に足す。

ユーザーコンテナは bridge ネットワークで動く。シミュレータ側のノードが IP アドレスではなく
ホスト名で登録されていて、その名前をここから引けないと、/competition_start などの
サービス呼び出しに失敗する。シミュレータはホストのネットワークで動くので、
その名前を ROS マスターの IP アドレスに向ける。
"""
import os
import socket
import sys
import time
from urllib.parse import urlparse

import rosgraph

MASTER_TIMEOUT_SEC = 30


def wait_for_nodes(master):
    """マスターにノードが登録されるまで待ち、ノード名の一覧を返す。"""
    deadline = time.time() + MASTER_TIMEOUT_SEC
    while time.time() < deadline:
        try:
            nodes = {n for group in master.getSystemState() for _, ns in group for n in ns}
            if nodes:
                return nodes
        except (OSError, rosgraph.MasterException):
            pass
        time.sleep(1)
    return set()


def resolves(host):
    try:
        socket.gethostbyname(host)
        return True
    except OSError:
        return False


def main():
    socket.setdefaulttimeout(5)
    master = rosgraph.Master("/fix_ros_hosts")
    master_ip = socket.gethostbyname(urlparse(os.environ["ROS_MASTER_URI"]).hostname)

    nodes = wait_for_nodes(master)
    if not nodes:
        print("[fix_ros_hosts] ROS マスターからノードの一覧を取れなかった")
        return 1

    hosts = set()
    for node in nodes:
        try:
            hosts.add(urlparse(master.lookupNode(node)).hostname)
        except (OSError, rosgraph.MasterException):
            continue  # 一覧を取ったあとに終了したノード

    missing = sorted(h for h in hosts if h and not resolves(h))
    if missing:
        with open("/etc/hosts", "a") as f:
            for host in missing:
                f.write(f"{master_ip} {host}\n")
    print(f"[fix_ros_hosts] 確認: {sorted(filter(None, hosts))} / 追加: {missing or 'なし'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
