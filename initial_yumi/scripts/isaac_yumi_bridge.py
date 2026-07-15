import json
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import carb
import omni.kit.app
import omni.usd


TOKEN = os.environ.get("ISAAC_BRIDGE_TOKEN", "yumi-local-bridge-2026")
HOST = "127.0.0.1"
PORT = int(os.environ.get("ISAAC_BRIDGE_PORT", "8150"))

_TASKS = {}
_QUEUE = queue.Queue()
_SUBSCRIPTION = None
_SERVER = None


def _json_response(handler, status, payload):
    body = json.dumps(payload, default=str).encode("utf-8")
    handler.send_response(status)
    handler.send_header("Content-Type", "application/json")
    handler.send_header("Content-Length", str(len(body)))
    handler.end_headers()
    handler.wfile.write(body)


def _authorized(handler):
    return handler.headers.get("X-Isaac-Bridge-Token") == TOKEN


def _stage_brief():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return {"stage": None, "prim_count": 0, "interesting": []}
    interesting = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        name = path.lower()
        if any(key in name for key in ("yumi", "cube", "finger", "pad", "grasp", "table")):
            interesting.append({"path": path, "type": prim.GetTypeName()})
        if len(interesting) >= 80:
            break
    return {
        "stage": str(stage.GetRootLayer().identifier),
        "prim_count": sum(1 for _ in stage.Traverse()),
        "interesting": interesting,
    }


def _execute_task(task):
    started = time.time()
    try:
        path = task["path"]
        with open(path, "r", encoding="utf-8") as f:
            code = compile(f.read(), path, "exec")
        namespace = {"__file__": path, "__name__": "__isaac_bridge_exec__"}
        exec(code, namespace, namespace)
        task["result"] = {"ok": True, "elapsed_s": round(time.time() - started, 3)}
    except Exception as exc:
        carb.log_error(f"Bridge task failed: {exc}")
        task["result"] = {
            "ok": False,
            "elapsed_s": round(time.time() - started, 3),
            "error": repr(exc),
        }
    finally:
        task["done"] = True


def _on_update(_event):
    while True:
        try:
            task = _QUEUE.get_nowait()
        except queue.Empty:
            return
        _execute_task(task)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        carb.log_info("Isaac bridge: " + fmt % args)

    def do_GET(self):
        if self.path in ("/health", "/ready"):
            return _json_response(self, 200, {"ok": True, "port": PORT})
        if not _authorized(self):
            return _json_response(self, 401, {"ok": False, "error": "unauthorized"})
        if self.path == "/brief":
            return _json_response(self, 200, _stage_brief())
        if self.path == "/status":
            return _json_response(
                self,
                200,
                {"ok": True, "tasks": _TASKS, "brief": _stage_brief()},
            )
        return _json_response(self, 404, {"ok": False, "error": "not found"})

    def do_POST(self):
        if not _authorized(self):
            return _json_response(self, 401, {"ok": False, "error": "unauthorized"})
        length = int(self.headers.get("Content-Length", "0"))
        try:
            payload = json.loads(self.rfile.read(length) or b"{}")
        except Exception:
            return _json_response(self, 400, {"ok": False, "error": "invalid json"})

        if self.path == "/run_file":
            path = payload.get("path")
            timeout = float(payload.get("timeout", 60))
            if not path or not os.path.exists(path):
                return _json_response(self, 400, {"ok": False, "error": "path missing"})
            task_id = str(int(time.time() * 1000))
            task = {"id": task_id, "path": path, "done": False, "result": None}
            _TASKS[task_id] = task
            _QUEUE.put(task)
            deadline = time.time() + timeout
            while time.time() < deadline and not task["done"]:
                time.sleep(0.05)
            return _json_response(self, 200, task)
        return _json_response(self, 404, {"ok": False, "error": "not found"})


def start_bridge():
    global _SUBSCRIPTION, _SERVER
    if _SUBSCRIPTION is None:
        stream = omni.kit.app.get_app().get_update_event_stream()
        _SUBSCRIPTION = stream.create_subscription_to_pop(_on_update, name="yumi_bridge_queue")
    if _SERVER is None:
        _SERVER = ThreadingHTTPServer((HOST, PORT), Handler)
        thread = threading.Thread(target=_SERVER.serve_forever, daemon=True)
        thread.start()
        carb.log_info(f"Isaac bridge listening on http://{HOST}:{PORT}")
    return {"ok": True, "host": HOST, "port": PORT}


start_bridge()
