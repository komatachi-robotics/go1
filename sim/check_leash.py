"""The driver is lost on the way, in simulation: the robot must stop and lie down softly by itself.

  MENAGERIE=.../unitree_go1 python sim/check_leash.py
"""
import csv
import json
import os
import time
import urllib.request

from stack import Stack


def main():
    os.environ["GO1_LEASH"] = "2.5"
    s = Stack(60, port=29700, eyes=True)

    def call(path, body=None):
        data = None if body is None else json.dumps(body).encode()
        return json.load(urllib.request.urlopen(urllib.request.Request(f"http://{s.env['GO1_LISTEN']}{path}", data), timeout=2))

    def until(phase, limit):
        end = time.monotonic() + limit
        while call("/state")["phase"] != phase:
            assert time.monotonic() < end, f"not {phase}: {call('/state')}"
            time.sleep(.05)

    def body():
        with open(s.log) as f:
            return [[float(r[k]) for k in ("t", "x", "z")] for r in list(csv.DictReader(f))[:-1]]

    try:
        call("/stand", {})
        until("standing", 9)
        end = time.monotonic() + 5  # heard, but no orders: it must stay up
        while time.monotonic() < end:
            assert call("/state")["phase"] == "standing", "lies down although the driver is there"
            time.sleep(.2)
        call("/goto", {"x": 4, "y": 0, "speed": .4})
        end = time.monotonic() + 3
        while time.monotonic() < end:
            call("/state")
            time.sleep(.1)
        k = len(body())
        time.sleep(10)  # silence
        rows = body()
        way, low = rows[-1][1] - rows[k][1], rows[-1][2]
        drop = max((a[2] - b[2]) / (b[0] - a[0]) for a, b in zip(rows[k:], rows[k + 25:]))
        q = call("/state")
        print(f"silent: walked on {way:.2f} m, then lay down at {drop:.2f} m/s, height {low:.2f} m, {q['phase']}, mission {q['mission']['state']}, fault {q['fault']}")
        assert way < 1.6 and low < .15 and drop < .25 and q["phase"] == "passive" and not q["fault"]
        print("lost driver passed")
    finally:
        s.close()


if __name__ == "__main__":
    main()
