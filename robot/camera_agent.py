#!/usr/bin/env python3
"""Go1 camera agent (runs on a Jetson Nano, Python 3.6, stdlib only).
A GStreamer pipeline keeps the newest JPEG frame in RAM; HTTP serves it."""
import subprocess, sys, time
from http.server import BaseHTTPRequestHandler, HTTPServer
NAME, DEV, PORT = sys.argv[1], sys.argv[2], int(sys.argv[3])
PATH = "/dev/shm/go1_%s.jpg" % NAME
PIPE = ["gst-launch-1.0", "-q", "v4l2src", "device=" + DEV, "!", "image/jpeg,width=1856,height=800", "!",
        "videorate", "!", "image/jpeg,framerate=5/1", "!", "multifilesink", "location=" + PATH]
proc = subprocess.Popen(PIPE)
class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        global proc
        if proc.poll() is not None: proc = subprocess.Popen(PIPE); time.sleep(2)
        data = b""
        for _ in range(20):
            try: data = open(PATH, "rb").read()
            except IOError: data = b""
            if data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9": break
            time.sleep(0.05)
        else:
            self.send_response(503); self.end_headers(); return
        self.send_response(200); self.send_header("Content-Type", "image/jpeg")
        self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)
HTTPServer(("0.0.0.0", PORT), H).serve_forever()
