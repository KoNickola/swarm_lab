"""Loopback-only JSON API and static frontend hosting for a laboratory workstation."""

from concurrent.futures import TimeoutError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import secrets
from urllib.parse import parse_qs, unquote, urlsplit

from swarm.web_bridge.configuration import catalog, load_config, plain


class BridgeServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, runtime, static_root=None):
        if address[0] not in ("127.0.0.1", "localhost"):
            raise ValueError("网页控制服务只允许监听本机回环地址")
        self.runtime = runtime
        self.token = secrets.token_urlsafe(32)
        self.static_root = Path(static_root).resolve() if static_root else None
        super().__init__(address, BridgeHandler)


class BridgeHandler(BaseHTTPRequestHandler):
    server_version = "SwarmBridge/1"

    def setup(self):
        super().setup()
        self.connection.settimeout(4.0)

    def log_message(self, format, *args):
        if len(args) > 1 and str(args[1]).startswith(("4", "5")):
            super().log_message(format, *args)

    def _json(self, value, status=200):
        data = json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(data)

    def _local_request(self):
        host = urlsplit("http://" + self.headers.get("Host", "")).hostname
        if host not in ("127.0.0.1", "localhost"):
            raise PermissionError("Host 不属于本机地址")
        origin = self.headers.get("Origin")
        if origin:
            parts = urlsplit(origin)
            if (parts.scheme != "http" or parts.hostname not in ("127.0.0.1", "localhost")
                    or parts.port not in (5173, 4173, self.server.server_port)):
                raise PermissionError("请求来源不被允许")

    def do_GET(self):
        try:
            self._local_request()
            path = urlsplit(self.path)
            if path.path == "/api/session":
                self._json({"schemaVersion": 1, "token": self.server.token})
            elif path.path == "/api/state":
                self._json(self.server.runtime.status())
            elif path.path == "/api/catalog":
                self._json({"configs": catalog()})
            elif path.path == "/api/config":
                module = parse_qs(path.query).get("module", [""])[0]
                self._json({"module": module, "config": plain(load_config(module))})
            elif path.path.startswith("/api/"):
                self._json({"error": "接口不存在"}, 404)
            else:
                self._static(path.path)
        except PermissionError as error:
            self._json({"error": str(error)}, 403)
        except Exception as error:
            self._json({"error": str(error)}, 400)

    def do_POST(self):
        try:
            self._local_request()
            if not secrets.compare_digest(self.headers.get("X-Swarm-Token", ""), self.server.token):
                raise PermissionError("会话令牌无效，请重新加载页面")
            client = self.headers.get("X-Swarm-Client", "")
            if not client or len(client) > 100:
                raise PermissionError("缺少有效页面标识")
            if self.headers.get("Transfer-Encoding"):
                raise ValueError("不支持分块请求")
            if self.headers.get_content_type() != "application/json":
                raise ValueError("接口仅接受 application/json")
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1_000_000:
                raise ValueError("请求体长度无效或超过 1 MB")
            payload = json.loads(self.rfile.read(length), parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
            if not isinstance(payload, dict):
                raise ValueError("请求体必须是 JSON 对象")
            path = urlsplit(self.path).path
            if path == "/api/heartbeat":
                self.server.runtime.heartbeat(client)
                self._json({"ok": True})
                return
            if path == "/api/configure":
                action = "configure"
            elif path == "/api/command":
                action = payload.pop("action", "")
                if action == "configure":
                    raise ValueError("配置请使用 /api/configure")
            else:
                self._json({"error": "接口不存在"}, 404)
                return
            self._json(self.server.runtime.request(action, payload, client))
        except PermissionError as error:
            self._json({"error": str(error)}, 403)
        except TimeoutError:
            self._json({"error": "设备操作超时；请检查服务端连接状态"}, 503)
        except Exception as error:
            self._json({"error": str(error)}, 409)

    def _static(self, url_path):
        root = self.server.static_root
        if root is None or not (root / "index.html").is_file():
            self._json({"error": "前端尚未构建；请在 web 目录执行 npm run build"}, 404)
            return
        target = (root / unquote(url_path).lstrip("/")).resolve()
        if root not in target.parents and target != root:
            raise PermissionError("静态资源路径无效")
        if url_path == "/":
            target = root / "index.html"
        if not target.is_file():
            self._json({"error": "资源不存在"}, 404)
            return
        data = target.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", mimetypes.guess_type(str(target))[0] or "application/octet-stream")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(data)
