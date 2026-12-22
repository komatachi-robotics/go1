"""Offline regression checks. Build the workspace in debug mode first."""
import io
import os
from pathlib import Path
import struct
import subprocess
import unittest
import tarfile
import tempfile

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from audit_boot import audit

from passive_state import frames


class Lockout(unittest.TestCase):
    def test_review_list_has_no_launchable_words(self):
        # The backed-up startup script splits words, even inside comments.
        words = Path("deploy/pi/startlist.review-only").read_text().split()
        self.assertIn("#sportMode", words)
        self.assertIn("#triggerSport", words)
        self.assertTrue(all(w.startswith("#") and w[1:].isalnum() for w in words))

    def test_autostart_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"boot.tar"
            with tarfile.open(path, "w") as archive:
                for name, data in [
                    (".startlist.sh", b"sportMode triggerSport"),
                    ("sportMode/log", b"SDK trigger detected\nTo TROTTING due to Margin too small\n"
                     b"No available obstacle range data !\n[Hot Damp]\n"),
                ]:
                    entry = tarfile.TarInfo(name)
                    entry.size = len(data)
                    archive.addfile(entry, io.BytesIO(data))
            with self.assertRaises(ValueError):
                audit(path)
            report = audit(path, autostart_root=True)
            self.assertTrue(report["blocked"])
            log = report["evidence"]["sportMode/log"]
            for key in ("sdk_triggers", "trotting_margin", "no_obstacle_range", "hot_damp"):
                self.assertEqual(log[key], 1)

    def test_commands_refused(self):
        target = Path(os.environ.get("CARGO_TARGET_DIR", "target")) / "debug"
        # Deliberately use only loopback, even if a future regression removes a guard.
        env = dict(PATH=os.environ["PATH"], GO1_POLICY="/nonexistent-model", GO1_MCU="127.0.0.1:19801",
                   GO1_CORE="127.0.0.1:19802", GO1_API="127.0.0.1:19803",
                   GO1_ROBOT="127.0.0.1:19804")
        for cmd in ["go1d", "go1-core", "go1-policy run", "go1-policy serve",
                    "go1-low probe", "go1-relay 127.0.0.1:19805 127.0.0.1:19804",
                    "go1ctl state", "go1-agent inspect"]:
            with self.subTest(cmd=cmd):
                binary, *args = cmd.split()
                result = subprocess.run([target/binary, *args], env=env, timeout=4,
                                        capture_output=True)
                self.assertEqual(result.returncode, 78, result.stderr)
                self.assertIn(b"locked out", result.stderr)

    def test_robot_mode_is_narrow(self):
        target = Path(os.environ.get("CARGO_TARGET_DIR", "target")) / "debug"
        # --robot: local addresses only, never together with simulation, and the motors only from the robot's Pi.
        cases = [("go1-policy serve --robot", dict(GO1_CORE="192.0.2.1:8010")), ("go1d --robot", dict(GO1_LISTEN="0.0.0.0:19803")),
                 ("go1d --robot", dict(GO1_LISTEN="127.0.0.1:19803", GO1_BACKEND="sport")), ("go1ctl --robot state", dict(GO1_API="192.0.2.1:8000")),
                 ("go1-policy serve --robot", dict(GO1_SIM="1", GO1_CORE="127.0.0.1:19802")),
                 ("go1-core --robot", dict(GO1_SIM="1", GO1_CORE_LISTEN="127.0.0.1:19802"))]
        if os.uname().machine != "aarch64":
            cases.append(("go1-core --robot", dict(GO1_CORE_LISTEN="127.0.0.1:19802")))
        for cmd, extra in cases:
            with self.subTest(cmd=cmd, extra=extra):
                binary, *args = cmd.split()
                result = subprocess.run([target/binary, *args], env=dict(PATH=os.environ["PATH"], **extra), timeout=4, capture_output=True)
                self.assertEqual(result.returncode, 78, result.stderr)

    def test_simulation_battery_rejects_non_loopback(self):
        target = Path(os.environ.get("CARGO_TARGET_DIR", "target")) / "debug"
        env = dict(PATH=os.environ["PATH"], GO1_SIM="1", GO1_MCU="127.0.0.1:19801",
                   GO1_CORE_LISTEN="127.0.0.1:19802", GO1_SIM_BMS="192.0.2.1:19803")
        # A valid local control endpoint ensures only the battery guard can reject.
        result = subprocess.run([target/"go1-core"], env=env, timeout=3,
                                capture_output=True, stdin=subprocess.DEVNULL)
        self.assertEqual(result.returncode, 78, result.stderr)
        self.assertNotIn(b"SIM-", result.stdout)

    def capture(self, low=False, zero=False, port=None):
        n = 820 if low else 1087
        frame = bytearray(42+n)
        frame[12:15] = b"\x08\x00\x45"
        frame[23] = 17
        frame[26:30] = bytes([192, 168, 123, 10 if low else 161])
        struct.pack_into("!H", frame, 16, n+28)
        struct.pack_into("!HHH", frame, 34, port or (8007 if low else 8082), 9000, n+8)
        frame[42:44] = b"\xfe\xef"
        if not zero:
            frame[42+(718 if low else 838)] = 91
            for i in range(12):
                struct.pack_into("<f", frame, 42+76+i*(32 if low else 38), i/8)
        return (struct.pack("<IHHIIII", 0xa1b2c3d4, 2, 4, 0, 0, 65535, 1)
                + struct.pack("<IIII", 1, 2, len(frame), len(frame)) + frame)

    def test_usage_replay(self):
        from passive_state import battery_usage
        capture = self.capture(low=True)
        record = bytearray(capture[24:])
        record[16+42+2] = 255
        struct.pack_into("<i",record,16+42+719,-1000)
        record[16+42+729:16+42+735] = bytes([125])*6
        stream = bytearray(capture[:24])
        for tick in range(5):
            struct.pack_into("<II",record,0,1+tick//4,(tick%4)*250000)
            struct.pack_into("<I",record,16+42+755,tick)
            stream.extend(record)
        result = battery_usage(io.BytesIO(stream))
        self.assertEqual(result["usage"]["covered_s"],1)
        self.assertAlmostEqual(result["usage"]["net_wh"],24/3600)
        with self.assertRaises(ValueError):
            battery_usage(io.BytesIO(stream + stream[24:]))

    def test_both_motor_layouts(self):
        for low in (True, False):
            state, = frames(io.BytesIO(self.capture(low)))
            self.assertEqual(state["joints"], [i/8 for i in range(12)])
            self.assertEqual(state["battery"], 91)

    def test_audit_distinguishes_idle_and_movement(self):
        for mode, speed in [(0, 0.), (2, .5)]:
            data = bytearray(self.capture()[:40+42+129])
            struct.pack_into("<II", data, 32, 171, 171)
            struct.pack_into("!H", data, 56, 157)
            data[66:74] = bytes([192, 168, 123, 162, 192, 168, 123, 161])
            struct.pack_into("!HHH", data, 74, 8090, 8082, 137)
            data[82+22] = mode
            struct.pack_into("<3f", data, 82+53, speed, 0., 0.)
            self.assertEqual(list(frames(io.BytesIO(data))), [])
            event, = frames(io.BytesIO(data), audit=True)
            self.assertEqual(event["source"], "192.168.123.162:8090")
            self.assertEqual((event["mode"], event["velocity"][0]), (mode, speed))
        event, = frames(io.BytesIO(self.capture(zero=True)), audit=True)
        self.assertEqual(event["kind"], "invalid_state")

    def test_motor_temperatures_and_imu(self):
        for low in (True, False):
            data = bytearray(self.capture(low))
            base = 40 + 42
            for i in range(12):
                data[base+75+(23+32*i if low else 29+38*i)] = 36+i
            struct.pack_into("<6f", data, base+38, 1, 2, 3, 4, 5, 6)
            event, = frames(io.BytesIO(data))
            self.assertEqual(event["motor_c"], list(range(36, 48)))
            self.assertEqual(event["gyro"], [1, 2, 3])
            self.assertEqual(event["accel"], [4, 5, 6])
            struct.pack_into("<f", data, base+38, float("nan"))
            with self.assertRaises(ValueError):
                list(frames(io.BytesIO(data)))

    def test_no_invented_state(self):
        self.assertEqual(list(frames(io.BytesIO(self.capture(port=3000)))), [])
        for bad in [b"", self.capture(zero=True), self.capture()[:-1]]:
            with self.assertRaises(ValueError):
                list(frames(io.BytesIO(bad)))


if __name__ == "__main__":
    unittest.main()
