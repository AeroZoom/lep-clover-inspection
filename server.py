#!/usr/bin/env python3
import json, os, signal, subprocess, threading
from http.server import HTTPServer, SimpleHTTPRequestHandler
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

PROJECT_DIR = os.path.expanduser("~/lep-clover-inspection")
WEB_DIR = os.path.join(PROJECT_DIR, "web")
GT_PATH = os.path.join(PROJECT_DIR, "worlds/ground_truth.json")
MAP_PATH = os.path.join(PROJECT_DIR, "worlds/aruco_map.yaml")

STATE = {"running": False, "status": "Ожидание старта", "towers": [], "insulators": [], "wires": [], "aruco": []}
MISSION_PROC = None

def load_static():
    if os.path.exists(GT_PATH):
        with open(GT_PATH, encoding="utf-8") as f:
            STATE["wires"] = json.load(f).get("wires", [])
    if os.path.exists(MAP_PATH):
        pts, cur = [], {}
        with open(MAP_PATH, encoding="utf-8") as f:
            for raw in f:
                s = raw.strip()
                if s.startswith("- id:"):
                    if "x" in cur and "y" in cur: pts.append(cur)
                    cur = {"id": int(s.split(":")[1].strip())}
                elif s.startswith("x:"): cur["x"] = float(s.split(":")[1].strip())
                elif s.startswith("y:"): cur["y"] = float(s.split(":")[1].strip())
        if "x" in cur and "y" in cur: pts.append(cur)
        STATE["aruco"] = pts

class WebBridge(Node):
    def __init__(self):
        super().__init__("lep_web_bridge")
        self.create_subscription(String, "/insulators", self.cb, 10)
    def cb(self, msg):
        try:
            d = json.loads(msg.data)
            STATE["towers"] = d.get("towers", [])
            STATE["insulators"] = d.get("insulators", [])
        except Exception:
            pass

def ros_loop():
    rclpy.init()
    n = WebBridge()
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)

def watch(p):
    global MISSION_PROC
    p.wait()
    STATE["running"] = False
    if STATE["status"] == "Выполняется обследование":
        STATE["status"] = "Миссия завершена"
    MISSION_PROC = None

class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=WEB_DIR, **kw)
    def _j(self, obj, code=200):
        b = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)
    def do_GET(self):
        if self.path == "/api/state":
            load_static()
            self._j(STATE)
        else:
            super().do_GET()
    def do_POST(self):
        global MISSION_PROC
        if self.path == "/api/start":
            if STATE["running"]:
                return self._j({"ok": False}, 400)
            STATE["running"] = True
            STATE["status"] = "Выполняется обследование"
            STATE["towers"] = []
            STATE["insulators"] = []
            MISSION_PROC = subprocess.Popen(["python3", os.path.join(PROJECT_DIR, "scripts/mission_node.py")])
            threading.Thread(target=watch, args=(MISSION_PROC,), daemon=True).start()
            self._j({"ok": True})
        elif self.path == "/api/stop":
            if MISSION_PROC and MISSION_PROC.poll() is None:
                MISSION_PROC.send_signal(signal.SIGINT)
            STATE["running"] = False
            STATE["status"] = "Прервано: посадка"
            subprocess.Popen(["ros2", "service", "call", "/mavros/cmd/land", "mavros_msgs/srv/CommandTOL", "{}"])
            self._j({"ok": True})
        elif self.path == "/api/kill":
            if MISSION_PROC and MISSION_PROC.poll() is None:
                MISSION_PROC.kill()
            STATE["running"] = False
            STATE["status"] = "KILL SWITCH: дизарм"
            subprocess.Popen(["ros2", "service", "call", "/mavros/cmd/arming", "mavros_msgs/srv/CommandBool", "{value: false}"])
            self._j({"ok": True})
        else:
            self._j({"err": 404}, 404)

if __name__ == "__main__":
    load_static()
    threading.Thread(target=ros_loop, daemon=True).start()
    print("SERVER READY: http://127.0.0.1:8085")
    HTTPServer(("0.0.0.0", 8085), Handler).serve_forever()
