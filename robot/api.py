#!/usr/bin/env python3
raise SystemExit("Go1 hardware locked out: this tool can transmit control commands")
"""Go1 HTTP API. Runs next to the unitree_ros driver (ROS 2 Humble) on the robot.
All motion is bounded: speed limits, max duration, automatic stop when a move ends."""
import json, math, os, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Empty
from unitree_ros.msg import BmsState

TOKEN = os.environ.get("GO1_API_TOKEN", "")
PORT = int(os.environ.get("GO1_API_PORT", "8000"))
CAMERAS = {"face": "http://192.168.123.13:8780/face.jpg"}
LIMITS = {"vx": 0.5, "vy": 0.25, "yaw": 0.8, "duration": 4.0}

class Robot(Node):
    def __init__(self):
        super().__init__("go1_api")
        self.odom = self.imu = self.bms = None
        self.posture = "standing"          # the driver stands the robot up at start
        self.move_id = 0
        self.lock = threading.Lock()
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 1)
        self.up = self.create_publisher(Empty, "/stand_up", 1)
        self.down = self.create_publisher(Empty, "/stand_down", 1)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", m), 1)
        self.create_subscription(Imu, "/imu", lambda m: setattr(self, "imu", m), 1)
        self.create_subscription(BmsState, "/bms_state", lambda m: setattr(self, "bms", m), 1)

    def state(self):
        s = {"posture": self.posture, "moving": self.moving()}
        if self.bms: s["battery_percent"] = int(self.bms.soc); s["battery_current_mA"] = int(self.bms.current)
        if self.odom:
            p, q, v = self.odom.pose.pose.position, self.odom.pose.pose.orientation, self.odom.twist.twist
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            s["pose"] = {"x": round(p.x, 3), "y": round(p.y, 3), "yaw_deg": round(math.degrees(yaw), 1), "height": round(p.z, 3)}
            s["velocity"] = {"vx": round(v.linear.x, 3), "vy": round(v.linear.y, 3), "yaw_rate": round(v.angular.z, 3)}
        return s

    def moving(self):
        return getattr(self, "_moving", False)

    def move(self, vx, vy, yaw, duration):
        with self.lock:
            self.move_id += 1; my = self.move_id
        def run():
            self._moving = True
            t = Twist(); t.linear.x, t.linear.y, t.angular.z = vx, vy, yaw
            end = time.time() + duration
            while time.time() < end and my == self.move_id:
                self.cmd.publish(t); time.sleep(0.05)
            if my == self.move_id:
                for _ in range(10): self.cmd.publish(Twist()); time.sleep(0.05)
                self._moving = False
        threading.Thread(target=run, daemon=True).start()

    def stop(self):
        with self.lock: self.move_id += 1
        for _ in range(10): self.cmd.publish(Twist()); time.sleep(0.05)
        self._moving = False

robot = None

class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def send(self, code, body, ctype="application/json"):
        if not isinstance(body, bytes): body = json.dumps(body).encode()
        self.send_response(code); self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
    def authed(self):
        if TOKEN and self.headers.get("Authorization") != "Bearer " + TOKEN:
            self.send(401, {"error": "missing or wrong bearer token"}); return False
        return True
    def do_GET(self):
        if not self.authed(): return
        if self.path == "/state": return self.send(200, robot.state())
        if self.path == "/": return self.send(200, {"endpoints": ["GET /state", "GET /camera/{name}.jpg", "POST /move", "POST /stop", "POST /stand", "POST /lie_down"], "cameras": list(CAMERAS), "limits": LIMITS})
        if self.path.startswith("/camera/") and self.path.endswith(".jpg"):
            url = CAMERAS.get(self.path[8:-4])
            if not url: return self.send(404, {"error": "unknown camera", "cameras": list(CAMERAS)})
            try: return self.send(200, urllib.request.urlopen(url, timeout=5).read(), "image/jpeg")
            except Exception as e: return self.send(502, {"error": "camera not available: %s" % e})
        self.send(404, {"error": "not found"})
    def do_POST(self):
        if not self.authed(): return
        n = int(self.headers.get("Content-Length") or 0)
        try: body = json.loads(self.rfile.read(n) or b"{}")
        except Exception: return self.send(400, {"error": "body must be JSON"})
        if self.path == "/stop": robot.stop(); return self.send(200, {"ok": True})
        if self.path == "/stand": robot.stop(); robot.up.publish(Empty()); robot.posture = "standing"; return self.send(200, {"ok": True})
        if self.path == "/lie_down": robot.stop(); robot.down.publish(Empty()); robot.posture = "lying"; return self.send(200, {"ok": True})
        if self.path == "/move":
            if robot.posture != "standing": return self.send(409, {"error": "robot is lying; POST /stand first"})
            try:
                v = {k: float(body.get(k, 0)) for k in ("vx", "vy", "yaw")}; d = float(body.get("duration", 1.0))
            except Exception: return self.send(400, {"error": "vx, vy, yaw, duration must be numbers"})
            for k in v:
                if abs(v[k]) > LIMITS[k]: return self.send(400, {"error": "%s over limit" % k, "limits": LIMITS})
            if not 0 < d <= LIMITS["duration"]: return self.send(400, {"error": "duration over limit", "limits": LIMITS})
            robot.move(v["vx"], v["vy"], v["yaw"], d)
            return self.send(202, {"ok": True, "moving_for_s": d})
        self.send(404, {"error": "not found"})

def main():
    global robot
    rclpy.init(); robot = Robot()
    threading.Thread(target=rclpy.spin, args=(robot,), daemon=True).start()
    ThreadingHTTPServer(("0.0.0.0", PORT), H).serve_forever()

if __name__ == "__main__":
    main()
