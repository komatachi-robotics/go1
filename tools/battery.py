"""Average battery current over N state samples (robot must not be driven by another client)."""
import os, socket, sys, time
sys.path.insert(0, os.environ.get("FREE_DOG_SDK", "../free-dog-sdk"))
from ucl.highCmd import highCmd
from ucl.highState import highState
n = int(sys.argv[1]) if len(sys.argv) > 1 else 20
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("192.168.123.162", 8090)); s.settimeout(0.5)
c = highCmd(); c.levelFlag = 0xEE; pkt = bytes(c.buildCmd()); cur = []; st = None
while len(cur) < n:
    s.sendto(pkt, ("192.168.123.161", 8082))
    try:
        st = highState(); st.parseData(s.recv(4096)); cur.append(st.bms.current)
    except socket.timeout: pass
    time.sleep(0.25)
print("current avg %d mA (min %d, max %d), SOC %d%%, mode %d" % (sum(cur)/len(cur), min(cur), max(cur), st.bms.SOC, st.mode))
