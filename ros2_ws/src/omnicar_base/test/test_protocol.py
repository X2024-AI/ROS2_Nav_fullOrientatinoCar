"""Golden-vector and robustness tests for the wire protocol.

The three GOLDEN vectors below are shared with the firmware unit test
(firmware/omnicar_f4/tests/host/test_protocol.c): both implementations must
produce and accept exactly these bytes.
"""

import pytest

from omnicar_base import protocol as p

GOLDEN_CMD_1 = "AA 55 01 01 2C 01 88 FF 00 00 C2 01 5E 70"      # seq 1, ENABLE, [300, -120, 0, 450]
GOLDEN_CMD_2 = "AA 55 7F 00 00 80 FF 7F FF FF 01 00 A4 7C"      # seq 127, 0, [-32768, 32767, -1, 1]
GOLDEN_STATUS = ("55 AA 2A 81 64 00 38 FF 2C 01 70 FE 01 00 00 00 FE FF FF FF A0 86 01 00 60 79 FE FF "
                 "10 00 E0 FF EC 01 8E 5D 15 16 17 18 2A 56 34 12 00 FF FF")

GOLDEN_STATUS_OBJ = p.Status(seq=0x2A, flags=0x81, rpm=[100, -200, 300, -400], ticks=[1, -2, 100000, -100000],
                             gyro=[16, -32, 492], vbat_mv=23950, temp=[21, 22, 23, 24],
                             last_cmd_seq=0x2A, mcu_ms=0x00123456)


def h(s: str) -> bytes:
    return bytes.fromhex(s.replace(" ", ""))


# ------------------------------------------------------------------ CRC
def test_crc_check_value():
    assert p.crc16(b"123456789") == 0x29B1


def test_crc_of_empty_input_is_init_value():
    assert p.crc16(b"") == 0xFFFF


# ------------------------------------------------------------- golden vectors
def test_golden_cmd_frames():
    assert p.pack_cmd(1, p.CMD_FLAG_ENABLE, [300, -120, 0, 450]) == h(GOLDEN_CMD_1)
    assert p.pack_cmd(127, 0, [-32768, 32767, -1, 1]) == h(GOLDEN_CMD_2)


def test_golden_status_frame():
    assert p.pack_status(GOLDEN_STATUS_OBJ) == h(GOLDEN_STATUS)
    assert p.unpack_status(h(GOLDEN_STATUS)) == GOLDEN_STATUS_OBJ


def test_frame_sizes():
    assert len(p.pack_cmd(0, 0, [0, 0, 0, 0])) == p.CMD_SIZE == 14
    assert len(p.pack_status(p.Status())) == p.STATUS_SIZE == 47


# ------------------------------------------------------------------ parser
def test_parser_decodes_single_frame():
    parser = p.Parser()
    cmds = parser.feed(h(GOLDEN_CMD_1))
    assert len(cmds) == 1
    assert cmds[0].seq == 1 and cmds[0].enable and cmds[0].rpm == [300, -120, 0, 450]
    assert parser.good_frames == 1 and parser.bad_frames == 0


def test_parser_survives_byte_dribble():
    parser = p.Parser()
    out = []
    for b in h(GOLDEN_CMD_1) + h(GOLDEN_CMD_2):
        out += parser.feed(bytes([b]))
    assert [c.seq for c in out] == [1, 127]


def test_parser_skips_leading_garbage():
    parser = p.Parser()
    out = parser.feed(b"\x00\x13\x55\xaa\x55" + h(GOLDEN_CMD_1))
    assert len(out) == 1 and out[0].rpm == [300, -120, 0, 450]


def test_parser_resumes_at_i_plus_one_not_at_next_header():
    """A corrupted frame whose payload contains the header AA 55 must not hide
    the valid frame that follows it."""
    frame = bytearray(p.pack_cmd(9, p.CMD_FLAG_ENABLE, [0x55AA, 0, 0, 0]))  # bytes 4..5 == AA 55
    assert frame[4:6] == p.CMD_SYNC
    frame[-1] ^= 0xFF                                                      # break the CRC
    parser = p.Parser()
    out = parser.feed(bytes(frame) + h(GOLDEN_CMD_1))
    assert [c.seq for c in out] == [1]
    # The embedded header is itself seen as a header with a bad CRC: count >= 1.
    assert parser.bad_frames >= 1 and parser.good_frames == 1


def test_parser_ignores_truncated_tail_until_completed():
    parser = p.Parser()
    assert parser.feed(h(GOLDEN_CMD_1)[:13]) == []
    out = parser.feed(h(GOLDEN_CMD_1)[13:])
    assert len(out) == 1 and out[0].seq == 1


def test_parser_clamps_wheel_commands():
    parser = p.Parser(rpm_limit=450)
    out = parser.feed(p.pack_cmd(0, p.CMD_FLAG_ENABLE, [30000, -30000, 450, -450]))
    assert out[0].rpm == [450, -450, 450, -450]


def test_parser_noise_does_not_crash():
    import os
    parser = p.Parser()
    assert parser.feed(os.urandom(4096)) == [] or True   # must not raise


def test_unpack_status_rejects_corruption():
    frame = bytearray(h(GOLDEN_STATUS))
    frame[5] ^= 0x01
    assert p.unpack_status(bytes(frame)) is None
    assert p.unpack_status(h(GOLDEN_STATUS)[:46]) is None
    assert p.unpack_status(b"\x00\x00" + h(GOLDEN_STATUS)[2:]) is None


def test_status_flag_helpers():
    st = p.unpack_status(h(GOLDEN_STATUS))
    assert st.has(p.ST_USB_CONFIG) and st.has(p.ST_RC_ONLINE)      # flags 0x81
    assert not st.has(p.ST_PORT_OPEN) and not st.has(p.ST_RC_MODE) and not st.has(p.ST_CAN_FAULT)
    assert st.vbat_mv == 23950


def test_gyro_conversion():
    # 2000 deg/s full scale is 32768 LSB
    assert p.GyroDpsToRadPerS(16.384) == pytest.approx(3.141592653589793 / 180.0)
