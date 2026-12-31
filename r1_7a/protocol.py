# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Unitree IM6014 wire format (pure stdlib). Angles and speeds are output-shaft rad and rad/s."""

import math
import struct
from dataclasses import dataclass

from .arm import tr

FEEDBACK_HEADER = b"\xfc\xee"
_FEEDBACK = struct.Struct("<BbBBhhiIH2x")
FEEDBACK_SIZE = len(FEEDBACK_HEADER) + _FEEDBACK.size + 4
_COMMAND = struct.Struct("<2sBxhhihh")


@dataclass(frozen=True, slots=True)
class Feedback:
    motor_id: int
    mode: int
    timeout: int
    temp_driver: int
    temp_winding: int
    voltage: float
    torque: float
    speed: float
    position: float
    error_code: int
    warning_code: int


def gear_ratio(motor_id: int) -> float:
    if motor_id in (0, 1):
        return 32.0
    if motor_id in (5, 6):
        return 16.0
    return 38.0 / 3.0


def _crc_entry(value: int) -> int:
    value <<= 24
    for _ in range(8):
        value = ((value << 1) ^ (0x04C11DB7 if value & 0x80000000 else 0)) & 0xFFFFFFFF
    return value


_CRC_TABLE = tuple(_crc_entry(i) for i in range(256))


def crc32(data: bytes) -> int:
    """CRC-32/MPEG-2 fed one little-endian 32-bit word at a time, matching MotorProtocol."""
    crc = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", data):
        crc ^= word
        for _ in range(4):
            crc = _CRC_TABLE[crc >> 24] ^ ((crc << 8) & 0xFFFFFFFF)
    return crc


def _float32(value: float) -> float:
    return struct.unpack("<f", struct.pack("<f", value))[0]


def _counts(value: float) -> int:
    # std::round breaks ties away from zero.
    return math.floor(value + 0.5) if value >= 0 else math.ceil(value - 0.5)


def _packet(
    motor_id: int,
    flags: int,
    torque: int = 0,
    speed: int = 0,
    position: int = 0,
    kp: int = 0,
    kd: int = 0,
) -> bytes:
    if not 0 <= motor_id <= 14:
        raise ValueError(tr("motorId"))
    try:
        data = _COMMAND.pack(b"\xfe\xee", flags | motor_id, torque, speed, position, kp, kd)
    except struct.error as exc:
        raise ValueError(tr("register")) from exc
    return data + struct.pack("<I", crc32(data))


def control_packet(
    motor_id: int,
    mode: int,
    timeout: bool,
    torque: float = 0.0,
    speed: float = 0.0,
    position: float = 0.0,
    kp: float = 0.0,
    kd: float = 0.0,
) -> bytes:
    """Encode stop (0) or FOC (1) using the SDK's float32 limits and scaling."""
    if mode not in (0, 1) or not all(map(math.isfinite, (torque, speed, position, kp, kd))):
        raise ValueError(tr("commandMode"))
    ratio = gear_ratio(motor_id)
    torque = _float32(min(max(torque, -162.13333), 162.12839))
    speed = _float32(min(max(speed, -253.97296), 253.96521))
    position = _float32(min(max(position, -32508.539), 32508.539))
    kp = _float32(min(max(kp, 0.0), 410.72525))
    kd = _float32(min(max(kd, 0.0), 102.68131))
    return _packet(
        motor_id,
        (mode << 4) | (0x80 if timeout else 0),
        _counts(torque / ratio * 2560),
        _counts(speed * ratio * 64 / math.tau),
        _counts(position * ratio * 32768 / math.tau),
        _counts(kp / (ratio * ratio) * 12800),
        _counts(kd / (ratio * ratio) * 51200),
    )


def clear_packet(motor_id: int) -> bytes:
    return _packet(motor_id, 0x60, torque=-256)


def reset_packet(motor_id: int) -> bytes:
    return _packet(motor_id, 0x70)


def parse_feedback(data: bytes) -> Feedback | None:
    if len(data) != FEEDBACK_SIZE or not data.startswith(FEEDBACK_HEADER):
        return None
    body = data[2:-4]
    if crc32(body) != int.from_bytes(data[-4:], "little"):
        return None
    flags, driver, winding, voltage, torque, speed, position, error, status = _FEEDBACK.unpack(body)
    motor_id = flags & 0x0F
    ratio = gear_ratio(motor_id)
    return Feedback(
        motor_id=motor_id,
        mode=(flags >> 4) & 7,
        timeout=flags >> 7,
        temp_driver=driver,
        temp_winding=winding,
        voltage=voltage / 2,
        torque=_float32(_float32(torque / 2560) * ratio),
        speed=_float32(speed / 64 * math.tau / ratio),
        position=_float32(position * math.tau / 32768 / ratio),
        error_code=error,
        warning_code=status >> 13,
    )
