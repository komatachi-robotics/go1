"""The body of the AI agent in simulation: go1-body in front of the whole control chain, asked over MCP as the agent does.

  MENAGERIE=.../unitree_go1 python sim/check_body.py

Stands up, crouches, steps to the side, turns and lies down, and feels each of it.
"""
import json
import subprocess
import threading
import time
import urllib.request

from stack import BIN, Stack

PORT = 19100
KEY = "simulation-" * 4


def main():
    s = Stack(90, port=PORT)
    listen = f"127.0.0.1:{PORT + 15}"
    s.env.update(GO1_BODY_LISTEN=listen, GO1_BODY_KEY=KEY)
    body = subprocess.Popen([BIN / "go1-body"], env=s.env, stderr=subprocess.DEVNULL)

    def call(name, **args):
        ask = {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": name, "arguments": args}}
        r = urllib.request.Request(f"http://{listen}/mcp", json.dumps(ask).encode(), {"Authorization": f"Bearer {KEY}", "Content-Type": "application/json"})
        with urllib.request.urlopen(r, timeout=15) as a:
            r = json.load(a)["result"]
        assert not r.get("isError"), (name, r)
        return json.loads(r["content"][0]["text"])

    def during(**args):
        """What it feels while it moves: the answer of the tool comes after the stop."""
        t = threading.Thread(target=call, args=("move",), kwargs=args)
        t.start(); time.sleep(2.5); v = call("feel"); t.join()
        return v

    def knees(v): return sum(leg["knee_deg"] for leg in v["legs"]) / 4

    try:
        time.sleep(1)
        lying = call("feel")
        assert lying["posture"] == "passive" and knees(lying) > 145, lying
        up = call("stand_up")
        assert up["result"] == "standing" and knees(up) < 110, up
        assert max(leg["load_nm"] for leg in up["legs"]) > 2, up
        deep = during(seconds=3, height_cm=-10)
        assert knees(deep) > knees(up) + 10, (knees(up), knees(deep))
        a = call("feel")["position"]
        b = call("move", seconds=4, left=0.2)["position"]
        assert b["y"] - a["y"] > 0.4 and abs(b["x"] - a["x"]) < 0.3, (a, b)
        t = call("turn", degrees=45)
        assert abs(t["position"]["heading_deg"] - b["heading_deg"] - 45) < 12, (b, t)
        end = call("lie_down")
        assert end["fault"] is None and knees(end) > 140, end
        print(f"body test passed: knees {knees(lying):.0f} lying, {knees(up):.0f} standing, {knees(deep):.0f} crouching; {b['y'] - a['y']:.2f} m to the left; {t['result']}")
    finally:
        body.terminate()
        s.close()


if __name__ == "__main__":
    main()
