raise SystemExit("Go1 hardware locked out: this tool can transmit control commands")
"""Acceptance test: FORCE_STAND with a small body pitch, in place. Then back to level."""
import os, socket, sys, time
sys.path.insert(0, os.environ.get("FREE_DOG_SDK", "../free-dog-sdk"))
from ucl.highCmd import highCmd
from ucl.highState import highState
from ucl.enums import MotorModeHigh
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("192.168.123.162", 8090)); s.settimeout(0.05)
def run(pitch, secs, label, encrypt=False):
    t0 = time.time(); last = None
    while time.time() - t0 < secs:
        c = highCmd(); c.levelFlag = 0xEE; c.mode = MotorModeHigh.FORCE_STAND
        c.euler = [0.0, pitch, 0.0]; c.encrypt = encrypt
        s.sendto(bytes(c.buildCmd()), ("192.168.123.161", 8082))
        try:
            d = s.recv(4096); st = highState(); st.parseData(d); last = st
        except socket.timeout: pass
        time.sleep(0.01)
    if last: print(label, "mode", last.mode, "rpy", [round(x,3) for x in last.imu.rpy], "h %.3f" % last.bodyHeight)
    else: print(label, "no state")
enc = len(sys.argv) > 1
run(0.0, 1.0, "level  ", enc); run(0.2, 2.5, "pitch.2", enc); run(0.0, 2.0, "level  ", enc)
