"""Read-only Go1 high-level state query. Sends HighCmd mode=IDLE with zero targets."""
import os, socket, sys, time
sys.path.insert(0, os.environ.get("FREE_DOG_SDK", "../free-dog-sdk"))
from ucl.highCmd import highCmd
from ucl.highState import highState
from ucl.common import decode_sn, decode_version

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("192.168.123.162", 8090)); s.settimeout(0.5)
cmd = highCmd(); cmd.levelFlag = 0xEE
pkt = bytes(cmd.buildCmd())
data = None
for i in range(10):
    s.sendto(pkt, ("192.168.123.161", 8082))
    try:
        data, addr = s.recvfrom(4096); break
    except socket.timeout:
        pass
if not data:
    print("NO REPLY from 192.168.123.161:8082"); sys.exit(1)
print("reply bytes:", len(data), "from", addr)
st = highState(); st.parseData(data)
print("head", st.head, "levelFlag", hex(st.levelFlag))
try: print("SN:", decode_sn(st.SN))
except Exception as e: print("SN raw:", bytes(st.SN).hex(), e)
try: print("version:", decode_version(st.version))
except Exception as e: print("version raw:", bytes(st.version).hex(), e)
print("mode", st.mode, "gait", st.gaitType, "bodyHeight %.3f" % st.bodyHeight)
print("battery SOC %d%%  current %d mA  cycles %d" % (st.bms.SOC, st.bms.current, st.bms.cycle))
print("imu rpy", [round(x,3) for x in st.imu.rpy], "temp", st.imu.temperature)
print("joint q   ", [round(m.q,2) for m in st.motorstate[:12]])
print("joint temp", [m.temperature for m in st.motorstate[:12]])
print("footForce", st.footForce)
