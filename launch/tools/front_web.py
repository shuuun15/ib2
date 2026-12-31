"""フロントカメラの画像を HTTP で出す。front_detect.py が使う（ROS に依存しない）。

/live            認識の枠を重ねた映像（M-JPEG）。監視画面がそのまま映す
/at?clock=<秒>   その時刻（シミュレーションの秒）にいちばん近い元の画像。run_mission.sh が、撮影した写真として残す
/status          画像の時刻と、見えている物（JSON）
"""
import json
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

NEAR = 1.0                                       # 時刻がこれより離れた画像は、写真として渡さない [s]


def nearest(images, clock):
    """images は [(時刻, 画像)]。clock にいちばん近い画像を返す。近い画像がなければ None"""
    when, image = min(images, key=lambda i: abs(i[0] - clock), default=(float("inf"), None))
    return image if abs(when - clock) <= NEAR else None


def pick(images, clock, limit=2.0):
    """images() の中から nearest を選ぶ。撮影の直後に聞かれるので、その時刻より後の画像が届くまで、limit 秒だけ待つ"""
    end = time.time() + limit
    while time.time() < end and not any(when >= clock for when, _ in images()):
        time.sleep(0.05)
    return nearest(images(), clock)


class Recent:
    """届いた画像を hold 秒だけとっておく。届く枚数はシミュレーションの速さで変わる（1秒に7〜18枚）ので、枚数では区切らない"""

    def __init__(self, hold=10.0):
        self._hold, self._kept = hold, deque()

    def put(self, came, clock, image):
        """came は届いた時刻、clock は画像の時刻（シミュレーションの秒）"""
        self._kept.append((came, clock, image))
        while came - self._kept[0][0] > self._hold:
            self._kept.popleft()

    def images(self):
        return [(clock, image) for _, clock, image in list(self._kept)]


class Live:
    """いちばん新しい JPEG を、見ている相手みんなに渡す"""

    def __init__(self):
        self._new, self._jpeg, self._count = threading.Condition(), None, 0

    def put(self, jpeg):
        with self._new:
            self._jpeg, self._count = jpeg, self._count + 1
            self._new.notify_all()

    def after(self, count):
        """count 枚目より新しい画像を待って、（何枚目か, JPEG）を返す"""
        with self._new:
            self._new.wait_for(lambda: self._count > count)
            return self._count, self._jpeg


def serve(port, live, at, status):
    """at(時刻) は JPEG か None、status() は JSON にできる値を返す"""

    class Page(BaseHTTPRequestHandler):
        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/live":
                self._stream()
            elif url.path == "/status":
                self._send("application/json", json.dumps(status()).encode())
            elif url.path == "/at":
                try:
                    jpeg = at(float(parse_qs(url.query)["clock"][0]))
                except (KeyError, ValueError):
                    jpeg = None
                self._send("image/jpeg", jpeg) if jpeg else self.send_error(404)
            else:
                self.send_error(404)

        def _send(self, kind, body):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Access-Control-Allow-Origin", "*")      # 監視画面は別のポートのページなので、読めるようにする
            self.end_headers()
            self.wfile.write(body)

        def _stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            count = 0
            try:
                self.wfile.write(b"--frame\r\n")
                while True:                      # 区切りを画像のすぐ後に送る。次の画像の前に送ると、Chrome は1枚遅れて映す
                    count, jpeg = live.after(count)
                    self.wfile.write(b"Content-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n%s\r\n--frame\r\n" % (len(jpeg), jpeg))
            except OSError:                      # 見ていた窓が閉じた
                self.close_connection = True

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("", port), Page)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server
