"""Offline regression checks. Build the workspace in debug mode first."""
import os
from pathlib import Path
import subprocess
import unittest


class Lockout(unittest.TestCase):
    def test_review_list_has_no_launchable_words(self):
        # The backed-up startup script splits words, even inside comments.
        words = Path("deploy/pi/startlist.review-only").read_text().split()
        self.assertIn("#sportMode", words)
        self.assertIn("#triggerSport", words)
        self.assertTrue(all(w.startswith("#") and w[1:].isalnum() for w in words))

    def test_commands_refused(self):
        target = Path(os.environ.get("CARGO_TARGET_DIR", "target")) / "debug"
        # Deliberately use only loopback, even if a future regression removes a guard.
        env = dict(PATH=os.environ["PATH"], GO1_POLICY="/nonexistent-model", GO1_MCU="127.0.0.1:19801",
                   GO1_CORE="127.0.0.1:19802", GO1_API="127.0.0.1:19803",
                   GO1_ROBOT="127.0.0.1:19804")
        for cmd in ["go1d", "go1-core", "go1-policy run", "go1-policy serve",
                    "go1ctl state"]:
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


if __name__ == "__main__":
    unittest.main()
