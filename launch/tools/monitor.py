"""飛行の監視画面。results/<回> の記録を読み、Chrome の窓に映す。./ib2 monitor が動かす。

使い方: monitor.py [--wait | --replay <回のフォルダ>]
  なし       飛んでいる回か、いちばん新しい回を見せる。次の飛行が始まれば、そちらへ移る
  --wait     前の回は見せずに、次の飛行を待つ（起動しただけで、まだ飛ばしていないとき）
  --replay   指定した回だけを見せる
読むのは記録だけで、シミュレータには何も送らない。この画面が止まっても飛行は続く。つながるのはこの PC の中からだけ（127.0.0.1）
"""
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qsl, urlparse

from flight import Flight

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.dirname(HERE)
PAGE = HERE + "/monitor.html"
BESIDE, NARROW = 1972, 1280                      # 端末の窓（start.sh）の右端と、その右に並べるのに要る幅 [画素]


class Watch:
    """どの回を見せるかを決め、その回の項目（flight.py）をためる"""

    def __init__(self, results, run=None, wait=False):
        self.results, self.replay = results, run is not None
        self.flight, self.items, self._lock = None, [], threading.Lock()
        folders = [] if wait else self._folders()
        if run or folders:
            self._open(run or folders[-1])

    def _folders(self):
        """回のフォルダを古い順に。名前には年がないので、更新の時刻で並べる"""
        return sorted((f.rstrip("/") for f in glob.glob(glob.escape(self.results) + "/*/")), key=os.path.getmtime)

    def _open(self, folder):
        self.flight, self.items = Flight(os.path.abspath(folder)), []

    def _follow(self):
        """飛んでいる回があれば、そちらへ移る"""
        if self.replay or (self.flight and self.flight.flying()):
            return
        flying = [f for f in self._folders() if Flight(f).flying()]
        if flying:
            self._open(flying[-1])

    def data(self, run, n):
        """画面が持っている続き（回 run の、n 個目から後）を返す。別の回に移ったら、始めから返す"""
        with self._lock:
            self._follow()
            f = self.flight
            if f is None:
                return dict(run=None, items=[], n=0, flying=False, replay=False, photos=[], late=0, still=0)
            self.items += f.read()
            name = os.path.basename(f.folder)
            return dict(run=name, items=self.items[n if run == name else 0:], n=len(self.items), flying=f.flying(), replay=self.replay, photos=sorted(self._photos()),
                        late=round(time.time() - f.wall, 1) if f.wall else 0, still=round(f.wall - f.moved, 1))      # 最後の記録からの秒数、時計が進んでいない秒数

    def _photos(self):
        """撮影の番号 → 写真のファイル"""
        files = glob.glob(glob.escape(self.flight.folder) + "/photos/[0-9][0-9]_*.jpg") if self.flight else []
        return {int(os.path.basename(f)[:2]): f for f in files}

    def photo(self, n):
        return self._photos().get(n)


def serve(watch, floor, port=0):
    class Page(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlparse(self.path)
            try:
                kind, body = self._answer(url.path, dict(parse_qsl(url.query)))
            except (KeyError, OSError, TypeError, ValueError):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _answer(self, path, query):
            photo = re.fullmatch(r"/photo/(\d+)", path)
            if path == "/data":
                return "application/json", json.dumps(watch.data(query.get("run"), int(query["n"])), ensure_ascii=False).encode()
            if photo:
                return "image/jpeg", read(watch.photo(int(photo.group(1))))
            kind, file = {"/": ("text/html; charset=utf-8", PAGE), "/floor": ("application/json", floor)}[path]
            return kind, read(file)

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Page)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def read(path):
    with open(path, "rb") as f:
        return f.read()


def place(width, height):
    """窓の位置と大きさ（左、上、幅、高さ）。端末の窓の右に並べる。並べる広さがなければ、画面いっぱいにする"""
    if width - BESIDE < NARROW:
        return 0, 27, width, height - 27
    return BESIDE, 27, width - BESIDE, round((width - BESIDE) * 9 / 16)


def screen():
    try:
        found = re.search(r"dimensions:\s+(\d+)x(\d+)", subprocess.run(["xdpyinfo"], capture_output=True, text=True).stdout)
    except OSError:
        found = None
    return (int(found.group(1)), int(found.group(2))) if found else (1920, 1080)


def browser():
    return next(filter(None, map(shutil.which, ("google-chrome", "chromium", "chromium-browser"))), None)


def main(args):
    replay = args[args.index("--replay") + 1] if "--replay" in args else None
    server = serve(Watch(RUN + "/results", run=replay, wait="--wait" in args), RUN + "/data/floor.json")
    x, y, w, h = place(*screen())
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    profile = tempfile.mkdtemp(prefix="ib2_monitor_")      # ふだん使う Chrome とは分ける。窓を閉じたことが、この Chrome の終わりで分かる
    chrome = None
    try:
        chrome = subprocess.Popen([browser(), "--app=http://127.0.0.1:%d/" % server.server_address[1], "--user-data-dir=" + profile, "--window-position=%d,%d" % (x, y), "--window-size=%d,%d" % (w, h),
                                   "--disable-gpu", "--no-first-run", "--no-default-browser-check", "--disable-sync", "--disable-background-networking", "--disable-component-update",
                                   "--disable-extensions", "--password-store=basic"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        chrome.wait()
    finally:
        signal.signal(signal.SIGTERM, signal.SIG_IGN)      # 片付けの途中で、もう一度止められても終わらせる
        if chrome and chrome.poll() is None:
            chrome.terminate()
            try:
                chrome.wait(5)
            except subprocess.TimeoutExpired:
                chrome.kill()
        for _ in range(10):                      # Chrome の子が、少しのあいだ書き続けることがある
            shutil.rmtree(profile, ignore_errors=True)
            if not os.path.exists(profile):
                break
            time.sleep(0.2)


if __name__ == "__main__":
    main(sys.argv[1:])
