"""Decode existing Ethernet PCAP from stdin. No sockets, commands or polling.

Accept classic PCAP with microsecond timestamps. Use a receive-only mirror
or an offline capture. Data are diagnostic only and never authorize motion.
"""
import argparse
import json
import math
import struct
import sys


# One unpack per motor array, with signed temperatures at offsets 23/29.
MOTORS = {32: struct.Struct("<" + "xf18xb8x"*12),
          38: struct.Struct("<" + "xf24xb8x"*12)}
IMU = struct.Struct("<9f")


def decode(frame, audit=False):
    # Untagged Ethernet, IPv4 without options, unfragmented UDP.
    if (len(frame) < 42 or frame[12:15] != b"\x08\x00\x45"
            or frame[23] != 17 or int.from_bytes(frame[20:22], "big") & 0x3fff):
        return None
    size = int.from_bytes(frame[16:18], "big")
    port, destination, length = struct.unpack_from("!HHH", frame, 34)
    if size != length + 20 or len(frame) < 14 + size:
        return None
    b = frame[42:14+size]
    if b[:2] != b"\xfe\xef":
        return None
    source = frame[26:30]
    if audit:
        peer = ".".join(map(str, source)) + ":" + str(port)
        dst = frame[30:34]
        if dst in (bytes([192, 168, 123, 161]), bytes([127, 0, 0, 1])) and destination == 8082 and len(b) == 129:
            velocity = struct.unpack_from("<3f", b, 53)
            if not all(map(math.isfinite, velocity)):
                return dict(kind="invalid_command", source=peer)
            return dict(kind="high_command", source=peer, mode=b[22], velocity=velocity)
        if dst == bytes([192, 168, 123, 10]) and destination == 8007 and len(b) == 614:
            return dict(kind="joint_command", source=peer)
    if source == bytes([192, 168, 123, 161]) and port == 8082 and len(b) == 1087:
        stride, soc, mode = 38, b[838], b[885]
    elif source == bytes([192, 168, 123, 10]) and port == 8007 and len(b) in (807, 820):
        stride, soc, mode = 32, b[718], None
    else:
        return None
    motors = MOTORS[stride].unpack_from(b, 75)
    q = list(motors[::2])
    imu = IMU.unpack_from(b, 38)
    if not 0 < soc <= 100 or not any(q) or not all(map(math.isfinite, q)) or not all(map(math.isfinite, imu)):
        if audit:
            return dict(kind="invalid_state", source=peer)
        raise ValueError("invalid or uninitialized telemetry")
    state = dict(mode=mode, battery=soc, joints=q, motor_c=list(motors[1::2]),
                 gyro=list(imu[:3]), accel=list(imu[3:6]), rpy=list(imu[6:]))
    if audit:
        state.update(kind="state", source=peer)
    return state


def records(stream):
    header = stream.read(24)
    order = {b"\xd4\xc3\xb2\xa1": "<", b"\xa1\xb2\xc3\xd4": ">"}.get(header[:4])
    if not order or len(header) != 24 or struct.unpack_from(order+"I", header, 20)[0] != 1:
        raise ValueError("expected classic Ethernet PCAP")
    while True:
        record = stream.read(16)
        if not record:
            return
        sec, us, n, original = struct.unpack(order+"IIII", record)
        if n > 65535 or n != original or us >= 1000000:
            raise ValueError("invalid or truncated capture")
        data = stream.read(n)
        if len(data) != n:
            raise ValueError("incomplete frame")
        yield sec*1000000+us, data


def frames(stream, audit=False):
    for timestamp, data in records(stream):
        state = decode(data, audit)
        if state is not None:
            yield dict(capture_us=timestamp, **state)


def battery_usage(stream):
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy" / "health"))
    from state_bms import LivePack, observe

    pack = LivePack()
    start = None
    now = 0
    for stamp, data in records(stream):
        if start is None:
            start = stamp
        elapsed = (stamp - start) / 1e6
        if elapsed < now:
            raise ValueError("capture timestamps went backwards")
        now = elapsed
        if data[12:14] == b"\x08\x00":
            ip = data[14:]
            pack.accept(ip, observe(ip), now)
    return dict(pack.display(now), capture_s=now)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--usage", action="store_true", help="summarize battery use by source")
    mode.add_argument("--audit", action="store_true", help="include command sources and invalid state events")
    args = parser.parse_args()
    count = 0
    try:
        if args.usage:
            result = battery_usage(sys.stdin.buffer)
            print(json.dumps(result))
            meters = [result["usage"], *result.get("unverified_usage", {}).values()]
            sys.exit(0 if any(m["covered_s"] for m in meters) else 1)
        for state in frames(sys.stdin.buffer, args.audit):
            print(json.dumps(state), flush=True)
            count += 1
    except (ValueError, struct.error) as error:
        sys.exit(str(error))
    if not count:
        sys.exit("No supported packets. Unknown robot state.")
