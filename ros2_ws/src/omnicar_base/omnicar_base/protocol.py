"""Wire protocol between ROS 2 (this side) and the base controller firmware.

Normative specification: ``docs/protocol.md`` in the project root.  The C
implementation is ``firmware/omnicar_f4/Core/Src/protocol.c``; both are checked
against the same golden vectors (``test/test_protocol.py`` and
``firmware/omnicar_f4/tests/host/test_protocol.c``).

All multi-byte fields are little-endian.  CRC16-CCITT-FALSE (poly 0x1021,
init 0xFFFF, no reflection, no final XOR) over every byte of the frame before
the CRC field; the CRC is transmitted low byte first.

CMD (NUC -> MCU), 14 bytes::

    AA 55 | seq u8 | flags u8 | w1..w4 i16 (rotor rpm) | crc16

STATUS (MCU -> NUC), 47 bytes, 100 Hz::

    55 AA | seq u8 | flags u8 | rpm[4] i16 | ticks[4] i32 | gyro xyz i16 |
    vbat u16 (mV) | temp[4] i8 (degC) | last_cmd_seq u8 | mcu_ms u32 | crc16
"""

from dataclasses import dataclass, field
import struct
from typing import List, Optional, Sequence

# ---------------------------------------------------------------- constants
CMD_SYNC = b"\xaa\x55"
STATUS_SYNC = b"\x55\xaa"
CMD_SIZE = 14
STATUS_SIZE = 47
WHEELS = 4

# CMD flags
CMD_FLAG_ENABLE = 0x01

# STATUS flags
ST_RC_ONLINE = 0x01        # DR16 remote is sending frames
ST_RC_MODE = 0x02          # 1: remote sticks, 0: host commands
ST_CMD_TIMEOUT = 0x04      # no valid CMD within the timeout
ST_IMU_OK = 0x08           # BMI088 answered WHO_AM_I
ST_CAN_FAULT = 0x10        # motor feedback lost / CAN error
ST_MOTORS_ENABLED = 0x20   # wheel targets are being applied
ST_PORT_OPEN = 0x40        # host application has the port open (DTR)
ST_USB_CONFIG = 0x80       # USB device enumerated and configured

CMD_SEQ_NONE = 0xFF

#: Wheel speeds on the wire are ROTOR rpm (C620 feedback unit). The M3508 reaches
#: ~9300 rotor rpm without load; the firmware rejects commands beyond this limit.
ROTOR_RPM_LIMIT = 9000

#: BMI088 gyro at +/-2000 deg/s: 16.384 LSB per deg/s.
GYRO_LSB_PER_DPS = 16.384
GyroDpsToRadPerS = lambda raw: (raw / GYRO_LSB_PER_DPS) * 3.141592653589793 / 180.0  # noqa: E731

_CMD_BODY = struct.Struct("<2sBB4h")
_STATUS_BODY = struct.Struct("<2sBB4h4i3hH4bBI")
assert _CMD_BODY.size + 2 == CMD_SIZE
assert _STATUS_BODY.size + 2 == STATUS_SIZE

# Field readers (offsets are byte positions in the frame, see the module docstring).
_U8 = struct.Struct("<B")
_I8 = struct.Struct("<b")
_I16 = struct.Struct("<h")
_I32 = struct.Struct("<i")
_U16 = struct.Struct("<H")
_U32 = struct.Struct("<I")


def _read_list(fmt: struct.Struct, buf: bytes, offset: int, count: int) -> List[int]:
    return [fmt.unpack_from(buf, offset + k * fmt.size)[0] for k in range(count)]


# ------------------------------------------------------------------- frames
@dataclass
class Command:
    """CMD frame: wheel speed targets in rotor rpm, wheel i == motor i."""

    seq: int = 0
    flags: int = 0
    rpm: List[int] = field(default_factory=lambda: [0, 0, 0, 0])

    @property
    def enable(self) -> bool:
        return bool(self.flags & CMD_FLAG_ENABLE)


@dataclass
class Status:
    """STATUS frame: telemetry snapshot from the firmware."""

    seq: int = 0
    flags: int = 0
    rpm: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    ticks: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    gyro: List[int] = field(default_factory=lambda: [0, 0, 0])   # raw LSB
    vbat_mv: int = 0
    temp: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    last_cmd_seq: int = CMD_SEQ_NONE
    mcu_ms: int = 0

    def has(self, flag: int) -> bool:
        return bool(self.flags & flag)


def crc16(data: bytes) -> int:
    """CRC16-CCITT-FALSE (check value of ``b"123456789"`` is 0x29B1)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _with_crc(body: bytes) -> bytes:
    return body + _U16.pack(crc16(body))


def _crc_of(frame: bytes) -> int:
    return _U16.unpack_from(frame, len(frame) - 2)[0]


def pack_cmd(seq: int, flags: int, rpm: Sequence[int]) -> bytes:
    if len(rpm) != WHEELS:
        raise ValueError("need %d wheel speeds, got %d" % (WHEELS, len(rpm)))
    return _with_crc(_CMD_BODY.pack(CMD_SYNC, seq & 0xFF, flags & 0xFF, *[int(v) for v in rpm]))


def pack_status(st: Status) -> bytes:
    """Serialize a STATUS frame (used by the fake MCU and the tests)."""
    return _with_crc(_STATUS_BODY.pack(
        STATUS_SYNC, st.seq & 0xFF, st.flags & 0xFF,
        *[int(v) for v in st.rpm], *[int(v) for v in st.ticks], *[int(v) for v in st.gyro],
        int(st.vbat_mv), *[int(v) for v in st.temp], st.last_cmd_seq & 0xFF, int(st.mcu_ms) & 0xFFFFFFFF))


def unpack_status(frame: bytes) -> Optional[Status]:
    """Parse one STATUS frame; ``None`` if it is not a valid frame."""
    if len(frame) < STATUS_SIZE or frame[:2] != STATUS_SYNC:
        return None
    if crc16(frame[:STATUS_SIZE - 2]) != _crc_of(frame):
        return None
    return Status(
        seq=_U8.unpack_from(frame, 2)[0],
        flags=_U8.unpack_from(frame, 3)[0],
        rpm=_read_list(_I16, frame, 4, WHEELS),
        ticks=_read_list(_I32, frame, 12, WHEELS),
        gyro=_read_list(_I16, frame, 28, 3),
        vbat_mv=_U16.unpack_from(frame, 34)[0],
        temp=_read_list(_I8, frame, 36, WHEELS),
        last_cmd_seq=_U8.unpack_from(frame, 40)[0],
        mcu_ms=_U32.unpack_from(frame, 41)[0],
    )


class Parser:
    """Byte-stream parser for CMD frames (used by the fake MCU on the host).

    Mirrors the firmware state machine: a sliding window of CMD_SIZE bytes; a
    window that is not a valid frame loses its OLDEST byte, so scanning resumes
    at i+1 (the header pattern also occurs inside int16 payloads).
    """

    def __init__(self, rpm_limit: int = 0) -> None:
        self.buf = bytearray()
        self.rpm_limit = rpm_limit
        self.good_frames = 0
        self.bad_frames = 0

    def feed(self, data: bytes) -> List[Command]:
        self.buf += data
        out = []
        while len(self.buf) >= CMD_SIZE:
            window = bytes(self.buf[:CMD_SIZE])
            if window[:2] == CMD_SYNC and crc16(window[:-2]) == _crc_of(window):
                out.append(Command(
                    seq=_U8.unpack_from(window, 2)[0],
                    flags=_U8.unpack_from(window, 3)[0],
                    rpm=[self._clamp(v) for v in _read_list(_I16, window, 4, WHEELS)]))
                self.good_frames += 1
                del self.buf[:CMD_SIZE]
            else:
                if window[:2] == CMD_SYNC:
                    self.bad_frames += 1
                del self.buf[:1]
        return out

    def _clamp(self, v: int) -> int:
        if self.rpm_limit > 0:
            v = max(-self.rpm_limit, min(self.rpm_limit, v))
        return v
