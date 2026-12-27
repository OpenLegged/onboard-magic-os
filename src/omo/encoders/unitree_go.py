"""Unitree Go2 LowCmd, using the aligned layout in unitree_ros2 motor_crc.h.

The project supplies motor order and explicitly marks slots 12 through 19
unused. Standard Go2 order is FR, FL, RR, RL, each hip, thigh, calf. Unused
slots keep the stop values from go2_stand_example.cpp. BMS, remote, lights,
fans and reserves stay zero. The checksum covers the raw structure assembled
by motor_crc.cpp, independent of ROS framing.
"""
from __future__ import annotations

from array import array
from binascii import crc32
from struct import Struct

_SI = dict(position="rad", velocity="rad/s", effort="Nm", kp="Nm/rad", kd="Nm/(rad/s)")
_FIELDS = dict(items="motor_cmd", position="q", velocity="dq", effort="tau", kp="kp", kd="kd")
_PACKET = dict(head=[0xFE, 0xEF], level_flag=0xFF, gpio=0)
_MODE = 1
_STOP = dict(q=2146000000.0, dq=16000.0, tau=0.0, kp=0.0, kd=0.0)
_MOTOR_KEYS = {"mode", *_STOP}
_MAX_FLOAT32 = float.fromhex("0x1.fffffep+127")

# Zero-filled spans include all unused fields and the C struct alignment.
# Header (24), 20 motors (36 each), trailer (64). Exclude the final CRC.
_HEADER = Struct("<3B21x")        # head, level_flag, frame_reserve, sn, version, bandwidth
_MOTOR = Struct("<B3x5f12x")      # mode, q, dq, tau, kp, kd, reserve
_TRAILER = Struct("<58xBx4x")     # BMS, wireless_remote, led, fan, gpio, reserve
_REFLECT = bytes(int(f"{n:08b}"[::-1], 2) for n in range(256))


def _checksum(frame):
    # Unitree processes each little-endian uint32 MSB first (poly 0x04C11DB7,
    # initial 0xffffffff). Reverse the words' bits for the reflected CRC-32
    # primitive, then undo its final complement and output reflection.
    words = array("I", frame)
    words.byteswap()
    reflected = crc32(words.tobytes().translate(_REFLECT)) ^ 0xFFFFFFFF
    return int.from_bytes(reflected.to_bytes(4, "little").translate(_REFLECT), "big")


def _valid_header(packet):
    return (packet.get("head") == _PACKET["head"]
            and packet.get("level_flag") == _PACKET["level_flag"]
            and packet.get("gpio") == _PACKET["gpio"]
            and all(type(v) is int for v in (*packet["head"], packet["level_flag"], packet["gpio"])))


class LowCmdV1:
    message_type = "unitree_go/msg/LowCmd"
    fields = {
        **{key: {"constant": value} for key, value in _PACKET.items()},
        "joints": {**_FIELDS, "mode": {"constant": _MODE}},
    }
    unused = dict(mode=_MODE, **_STOP)

    def validate(self, bindings):
        if len(bindings) != 1:
            raise ValueError("Go2 LowCmd requires a single output binding")
        spec = bindings[0]
        if spec.get("type") != self.message_type:
            raise ValueError(f"Go2 LowCmd requires type {self.message_type}")
        joints = spec.get("joints")
        if ("joint" in spec or not isinstance(joints, list) or len(joints) != 12
                or not all(isinstance(j, str) and j for j in joints) or len(set(joints)) != 12):
            raise ValueError("Go2 LowCmd requires 12 distinct joints in motor order")
        selectors = spec.get("selectors")
        if "selectors" in spec and (
            selectors != [{"index": i} for i in range(12)]
            or any(type(s["index"]) is not int for s in selectors)
        ):
            raise ValueError("Go2 LowCmd supports only motor indices 0 through 11")
        unused = spec.get("unused")
        if (not isinstance(unused, list) or len(unused) != 8
                or not all(type(i) is int for i in unused) or sorted(unused) != list(range(12, 20))):
            raise ValueError("Go2 LowCmd requires explicit unused motor indices 12 through 19")
        if spec.get("fields") != _FIELDS:
            raise ValueError(f"Go2 LowCmd requires fields {_FIELDS}")
        if spec.get("units", _SI) != _SI:
            raise ValueError("Go2 LowCmd requires SI units")
        constants = spec.get("constants")
        if (constants != {"packet": _PACKET, "joints": {"mode": _MODE}}
                or not _valid_header(constants["packet"])
                or type(constants["joints"]["mode"]) is not int):
            raise ValueError("Go2 LowCmd allows only its built-in constants")

    def encode(self, packet):
        """Write the checksum after applying all motor and header constants."""
        if (not isinstance(packet, dict)
                or packet.keys() - {"head", "level_flag", "gpio", "motor_cmd", "crc"}
                or not _valid_header(packet)):
            raise ValueError("invalid Go2 LowCmd header or unexpected fields")
        motors = packet.get("motor_cmd")
        if not isinstance(motors, list) or len(motors) != 20:
            raise ValueError("Go2 LowCmd requires 20 motor_cmd entries")
        frame = bytearray(_HEADER.size + 20 * _MOTOR.size + _TRAILER.size)
        _HEADER.pack_into(frame, 0, *packet["head"], packet["level_flag"])
        offset = _HEADER.size
        for i, motor in enumerate(motors):
            if (not isinstance(motor, dict) or motor.keys() != _MOTOR_KEYS
                    or type(motor["mode"]) is not int or motor["mode"] != _MODE):
                raise ValueError(f"invalid Go2 motor_cmd[{i}] fields or mode")
            values = motor["q"], motor["dq"], motor["tau"], motor["kp"], motor["kd"]
            if (not all(type(v) in (float, int) and abs(v) <= _MAX_FLOAT32 for v in values)
                    or motor["kp"] < 0 or motor["kd"] < 0):
                raise ValueError(f"invalid Go2 motor_cmd[{i}] float32 values or gains")
            if i >= 12 and any(motor[k] != v for k, v in _STOP.items()):
                raise ValueError(f"Go2 motor_cmd[{i}] must contain stop values")
            _MOTOR.pack_into(frame, offset, motor["mode"], *values)
            offset += _MOTOR.size
        _TRAILER.pack_into(frame, offset, packet["gpio"])
        packet["crc"] = _checksum(frame)


ENCODERS = {"lowcmd.v1": LowCmdV1()}
