"""Inject faults against release binaries using a fake board on loopback only."""
import json
import os
from pathlib import Path
import select
import socket
import struct
import subprocess
import tempfile
import time
import unittest

BIN = Path(os.environ.get("CARGO_TARGET_DIR", "target")) / "release"


def udp():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(1)
    return sock


def endpoint(addr):
    return f"127.0.0.1:{addr[1]}"


def target(seq):
    return struct.pack("<4sI", b"G1LC", seq) + struct.pack("<5f", 0, 0, 0, 20, 1)*12


class FaultTests(unittest.TestCase):
    def setUp(self):
        self.bms = udp()
        self.addCleanup(self.bms.close)
        self.board, self.client, self.other = udp(), udp(), udp()
        for sock in (self.board, self.client, self.other):
            self.addCleanup(sock.close)
        self.client.setblocking(False)
        with udp() as port:
            self.addr = port.getsockname()
        self.frame = bytearray(820)
        self.frame[:3] = b"\xfe\xef\xff"
        self.frame[718] = 90
        self.frame[729:735] = bytes([128]*6)
        struct.pack_into("<f", self.frame, 22, 1)
        for i in range(12):
            struct.pack_into("<f", self.frame, 76+32*i, (0, 1.15, -2.72)[i%3])
        self.tick = 0
        self.status = None
        self.launch()

    def launch(self):
        env = dict(os.environ, GO1_SIM="1", GO1_CORE_RT="0",
                   GO1_SIM_BMS=endpoint(self.bms.getsockname()),
                   GO1_MCU=endpoint(self.board.getsockname()), GO1_CORE_LISTEN=endpoint(self.addr))
        self.proc = subprocess.Popen([BIN/"go1-core"], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, env=env)
        self.addCleanup(self.shutdown, self.proc)
        self.assertTrue(select.select([self.proc.stdout], [], [], 2)[0])
        self.challenge = self.proc.stdout.readline()
        self.assertTrue(self.challenge.startswith(b"SIM-"))

    @staticmethod
    def shutdown(proc):
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=2)
        proc.stdin.close()
        proc.stdout.close()

    def pump(self, seconds, reply=True, frozen=False):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            cmd, peer = self.board.recvfrom(1024)
            self.assertEqual(len(cmd), 614)
            if not frozen:
                self.tick += 2
            struct.pack_into("<I", self.frame, 755, self.tick)
            if reply:
                self.board.sendto(self.frame, peer)
            while True:
                try:
                    state = self.client.recv(512)
                except BlockingIOError:
                    break
                self.status = tuple(state[8:10])
        return [struct.unpack_from("<hHH", cmd, 31+i*27) for i in range(12)]

    def send(self, data):
        self.client.sendto(data, self.addr)

    def start_active(self):
        self.proc.stdin.write(self.challenge)
        self.proc.stdin.flush()
        self.send(b"G1SB")
        self.assertEqual(self.pump(.32), [(0, 0, 0)]*12)
        self.assertEqual(self.status, (0, 0))
        self.send(target(1))
        self.assertEqual(self.pump(.025), [(0, 640, 16)]*12)
        self.assertEqual(self.status, (1, 0))

    def latched(self, code):
        # Even a fresh state, target and subscription must not clear the fault.
        self.pump(.02)
        self.assertEqual(self.status, (3, code))
        self.send(b"G1SB")
        self.send(target(2))
        self.assertEqual(self.pump(.025), [(0, 0, 48)]*12)
        self.assertEqual(self.status, (3, code))

    def test_battery_without_control_client(self):
        struct.pack_into("<4BiH4b10B", self.frame, 715, 1, 2, 1, 21, -1234, 88,
                         -1, 22, 23, 24, 110, 111, 112, 113, 114, 115, 0, 0, 0, 0)
        self.assertEqual(self.pump(.66), [(0, 0, 0)]*12)
        reports = [json.loads(self.bms.recv(1024)) for _ in range(3)]
        self.assertEqual([r["status"] for r in reports], ["low_unconfirmed"]*2+["low"])
        for r in reports:
            self.assertTrue(r["simulation"])
            self.assertEqual(r["soc"], 21)
            self.assertEqual(r["current_ma"], -1234)
            self.assertEqual(r["pack_mv"], 21600)
            self.assertEqual(r["temps_c"], [-1, 22, 23, 24])
        self.pump(.22, frozen=True)
        stale = json.loads(self.bms.recv(1024))
        self.assertEqual(stale["status"], "unknown")
        self.assertIsNone(stale["soc"])
        self.frame[718] = 90
        self.pump(.20)
        self.assertEqual(json.loads(self.bms.recv(1024))["status"], "above_threshold")
        self.frame[729] = 0
        self.pump(.20)
        self.assertEqual(json.loads(self.bms.recv(1024))["status"], "unknown")

    def test_remote_stop_wins_and_latches(self):
        self.start_active()
        # Remote on, sticks centred: no effect.
        self.frame[759:761] = b"\x55\x51"
        self.send(target(2))
        self.pump(.02)
        self.assertEqual(self.status, (1, 0))
        for buttons in (0x0200, 0x0020):  # B alone, L2 alone
            struct.pack_into("<H", self.frame, 761, buttons)
            self.pump(.01)
            self.assertEqual(self.status, (1, 0))
        struct.pack_into("<H", self.frame, 761, 0x0220)
        self.pump(.01)
        struct.pack_into("<H", self.frame, 761, 0)
        self.send(target(3))
        self.assertEqual(self.pump(.025), [(0, 0, 48)]*12)
        self.assertEqual(self.status, (3, 14))

    def test_reserve_cannot_arm(self):
        self.frame[718] = 29
        self.proc.stdin.write(self.challenge)
        self.proc.stdin.flush()
        self.send(b"G1SB")
        self.assertEqual(self.pump(.32), [(0, 0, 0)]*12)
        self.send(target(1))
        self.latched(13)

    def test_active_low_battery_latches(self):
        self.start_active()
        self.frame[718] = 25
        self.pump(.02)
        self.frame[718] = 90
        self.latched(13)

    def test_duplicate_with_invalid_cells_latches(self):
        self.start_active()
        self.frame[729] = 0
        self.pump(.02,frozen=True)
        self.frame[729] = 128
        self.latched(13)

    def test_cold_start(self):
        self.send(b"G1SB")
        self.pump(.32)
        self.send(target(1))
        self.latched(10)

    def test_restart_rejects_old_permission(self):
        self.start_active()
        old = self.challenge
        self.shutdown(self.proc)
        self.launch()
        self.assertNotEqual(old, self.challenge)
        self.proc.stdin.write(old)
        self.proc.stdin.flush()
        self.send(b"G1SB")
        self.pump(.32)
        self.send(target(1))
        self.latched(10)

    def test_stop(self):
        self.start_active()
        self.proc.stdin.write(b"STOP\n")
        self.proc.stdin.flush()
        self.latched(10)

    def test_partial_stop(self):
        self.start_active()
        self.proc.stdin.write(b"S")
        self.proc.stdin.flush()
        self.latched(10)

    def test_stop_packet(self):
        self.start_active()
        self.other.sendto(b"G1ST", self.addr)
        self.latched(10)

    def test_supervisor_lost(self):
        self.start_active()
        self.proc.stdin.close()
        self.latched(10)

    def test_second_client(self):
        self.start_active()
        self.other.sendto(b"G1SB", self.addr)
        self.latched(8)

    def test_replay(self):
        self.start_active()
        self.send(target(1))
        self.latched(9)

    def test_missing_targets(self):
        self.start_active()
        self.pump(.11)
        self.latched(7)

    def test_board_loss(self):
        self.start_active()
        self.pump(.065, reply=False)
        self.latched(5)

    def test_frozen_board(self):
        self.start_active()
        self.pump(.065, frozen=True)
        self.latched(5)

    def test_pre_reboot_front_thighs(self):
        self.reject_pose([-.325, .306, -2.791, .251, .533, -2.797,
                          -.452, 1.145, -2.758, .343, 1.22, -2.777])

    def test_reject_extended_rear_legs(self):
        self.reject_pose([.071, 1.514, -2.722, -.124, 1.527, -2.542,
                          .632, .952, -.928, -.691, .983, -.966])

    def reject_pose(self, angles):
        for i, angle in enumerate(angles):
            struct.pack_into("<f", self.frame, 76+32*i, angle)
        self.proc.stdin.write(self.challenge)
        self.proc.stdin.flush()
        self.send(b"G1SB")
        self.assertEqual(self.pump(.32), [(0, 0, 0)]*12)
        self.send(target(1))
        self.latched(12)

    def test_loop_stall(self):
        import signal
        self.start_active()
        self.proc.send_signal(signal.SIGSTOP)
        try:
            time.sleep(.075)
            self.send(target(2))
        finally:
            self.proc.send_signal(signal.SIGCONT)
        self.latched(11)

    def test_hot_duplicate_tick(self):
        self.start_active()
        self.frame[75+23] = 90
        self.pump(.01, frozen=True)
        self.frame[75+23] = 30
        self.latched(2)

    def test_invalid_sensor(self):
        self.start_active()
        struct.pack_into("<f", self.frame, 76, float("nan"))
        self.pump(.01)
        struct.pack_into("<f", self.frame, 76, 0.)
        self.latched(6)

    def test_invalid_target(self):
        self.start_active()
        self.send(b"G1LC")
        self.latched(4)


class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.core, self.api, self.other = udp(), udp(), udp()
        for sock in (self.core, self.api, self.other):
            self.addCleanup(sock.close)
        with udp() as port:
            self.addr = port.getsockname()
        env = dict(os.environ, GO1_SIM="1", GO1_CORE=endpoint(self.core.getsockname()),
                   GO1_POLICY="models/wtw.bin", GO1_POLICY_LISTEN=endpoint(self.addr))
        self.log = tempfile.TemporaryFile()
        self.addCleanup(self.log.close)
        proc = subprocess.Popen([BIN/"go1-policy", "serve"], env=env, stdout=subprocess.DEVNULL,
                                stderr=self.log)
        self.policy_proc = proc
        self.addCleanup(proc.wait, timeout=2)
        self.addCleanup(proc.terminate)
        self.core.settimeout(4)
        sub, self.policy = self.core.recvfrom(1024)
        self.assertEqual(sub, b"G1SB")
        self.tick = 0
        self.stops = 0
        self.targets = 0
        self.phase = None
        self.command(1, 0)
        self.pump(.06)
        self.assertEqual(self.phase, 0)

    def command(self, seq, action, other=False):
        frame = struct.pack("<4sIBB2x6f", b"G1PC", seq, action, 0, *([0.]*6))
        (self.other if other else self.api).sendto(frame, self.addr)

    def pump(self, duration):
        end = time.monotonic()+duration
        while time.monotonic() < end:
            self.tick += 1
            state = bytearray(208)
            struct.pack_into("<4sIBBBxf", state, 0, b"G1LS", self.tick, 0, 0, 90, 1.)
            struct.pack_into("<f", state, 52+8, -2.72)
            self.core.sendto(state, self.policy)
            for sock in select.select([self.core, self.api], [], [], .005)[0]:
                data = sock.recv(512)
                if data.startswith(b"G1LC"):
                    self.targets += 1
                elif data == b"G1ST":
                    self.stops += 1
                elif data.startswith(b"G1PS"):
                    self.phase = data[8]

    def stopped(self):
        self.pump(.08)
        self.assertEqual(self.phase, 5)
        self.assertGreater(self.stops, 0)
        count = self.targets
        self.command(3, 1)
        self.pump(.08)
        self.assertEqual(self.phase, 5)
        self.assertEqual(self.targets, count)

    def test_policy_rejects_low_charge_between_good_samples(self):
        state = bytearray(208)
        struct.pack_into("<4sIBBBxf", state, 0, b"G1LS", self.tick+1, 1, 0, 25, 1.)
        struct.pack_into("<f", state, 52+8, -2.72)
        self.core.sendto(state, self.policy)
        self.tick += 1
        self.stopped()

    def test_fault_between_good_samples(self):
        state = bytearray(208)
        struct.pack_into("<4sIBBBxf", state, 0, b"G1LS", self.tick+1, 3, 5, 90, 1.)
        self.core.sendto(state, self.policy)
        self.tick += 1
        self.stopped()

    def test_old_core_tick(self):
        self.tick -= 5
        self.stopped()

    def test_no_catchup_after_missed_policy_deadline(self):
        import signal
        self.command(2, 1)
        self.pump(.06)
        self.assertGreater(self.targets, 0)
        self.policy_proc.send_signal(signal.SIGSTOP)
        try:
            self.pump(.055)
        finally:
            self.policy_proc.send_signal(signal.SIGCONT)
        self.stopped()

    def test_delayed_core(self):
        time.sleep(.09)
        self.stopped()

    def test_walk_cannot_stand_up(self):
        self.command(2, 2)
        self.stopped()
        self.assertEqual(self.targets, 0)

    def test_other_sender(self):
        self.command(2, 1, other=True)
        self.stopped()
        self.assertEqual(self.targets, 0)

    def test_policy_replay(self):
        self.command(1, 1)
        self.stopped()
        self.assertEqual(self.targets, 0)

    def test_jump_cannot_stand_up(self):
        self.command(2, 4)
        self.stopped()
        self.assertEqual(self.targets, 0)

    def test_jump_runs_once_then_stands(self):
        self.command(2, 1)
        seq = 3
        phases = []
        end = time.monotonic()+6.6
        while time.monotonic() < end:
            # Ask for the jump all the time: it must run once only.
            self.command(seq, 1 if not phases or 2 not in phases else 4)
            seq += 1
            self.pump(.04)
            if not phases or phases[-1] != self.phase:
                phases.append(self.phase)
        self.log.seek(0)
        self.assertEqual(phases, [1, 2, 6, 1, 2], self.log.read())

    def test_passive_latches(self):
        self.command(2, 1)
        self.pump(.06)
        self.assertGreater(self.targets, 0)
        self.command(3, 0)
        self.stopped()

    def test_stale_stand(self):
        self.command(2, 1)
        self.pump(.35)
        self.assertGreater(self.targets, 0)
        self.stopped()


if __name__ == "__main__":
    unittest.main()
