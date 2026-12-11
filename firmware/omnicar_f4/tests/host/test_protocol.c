/**
 ******************************************************************************
 * @file    test_protocol.c
 * @brief   Host unit test of the firmware wire protocol (no HAL needed).
 *
 *          Uses the same golden vectors as
 *          ros2_ws/src/omnicar_base/test/test_protocol.py, so a passing test
 *          on both sides proves that the firmware and the ROS 2 node speak
 *          byte-identical frames.
 *
 *          Run:  make -C firmware/omnicar_f4/tests/host run
 ******************************************************************************
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "protocol.h"

static int failures = 0;

#define CHECK(cond) \
    do { \
        if (!(cond)) { \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++; \
        } \
    } while (0)

/* Golden vectors (see docs/protocol.md). */
static const char *GOLDEN_CMD_1 = "AA 55 01 01 2C 01 88 FF 00 00 C2 01 5E 70";
static const char *GOLDEN_CMD_2 = "AA 55 7F 00 00 80 FF 7F FF FF 01 00 A4 7C";
static const char *GOLDEN_STATUS =
    "55 AA 2A 81 64 00 38 FF 2C 01 70 FE 01 00 00 00 FE FF FF FF A0 86 01 00 60 79 FE FF "
    "10 00 E0 FF EC 01 8E 5D 15 16 17 18 2A 56 34 12 00 FF FF";

static int hexval(char c)
{
    if ((c >= '0') && (c <= '9')) return c - '0';
    if ((c >= 'A') && (c <= 'F')) return c - 'A' + 10;
    if ((c >= 'a') && (c <= 'f')) return c - 'a' + 10;
    return -1;
}

static uint32_t from_hex(const char *s, uint8_t *out)
{
    uint32_t n = 0U;
    int hi = -1;

    for (; *s != '\0'; s++) {
        int v = hexval(*s);
        if (v < 0) {
            continue;   /* skip spaces */
        }
        if (hi < 0) {
            hi = v;
        } else {
            out[n++] = (uint8_t)((hi << 4) | v);
            hi = -1;
        }
    }
    return n;
}

static void test_crc(void)
{
    CHECK(Protocol_Crc16((const uint8_t *)"123456789", 9U) == 0x29B1U);
    CHECK(Protocol_Crc16((const uint8_t *)"", 0U) == 0xFFFFU);
}

static void test_pack_cmd(void)
{
    uint8_t golden[64];
    uint8_t buf[64];
    Protocol_Cmd cmd;
    uint32_t n;

    cmd.seq = 1U;
    cmd.flags = PROTO_CMD_FLAG_ENABLE;
    cmd.rpm[0] = 300; cmd.rpm[1] = -120; cmd.rpm[2] = 0; cmd.rpm[3] = 450;
    n = Protocol_PackCmd(buf, &cmd);
    CHECK(n == PROTO_CMD_SIZE);
    CHECK(n == from_hex(GOLDEN_CMD_1, golden));
    CHECK(memcmp(buf, golden, n) == 0);

    cmd.seq = 127U;
    cmd.flags = 0U;
    cmd.rpm[0] = -32768; cmd.rpm[1] = 32767; cmd.rpm[2] = -1; cmd.rpm[3] = 1;
    n = Protocol_PackCmd(buf, &cmd);
    CHECK(n == from_hex(GOLDEN_CMD_2, golden));
    CHECK(memcmp(buf, golden, n) == 0);
}

static void test_pack_status(void)
{
    uint8_t golden[64];
    uint8_t buf[64];
    Protocol_Status st;
    Protocol_Status back;
    uint32_t n;

    memset(&st, 0, sizeof(st));
    st.seq = 0x2AU;
    st.flags = 0x81U;
    st.rpm[0] = 100;   st.rpm[1] = -200;  st.rpm[2] = 300;   st.rpm[3] = -400;
    st.ticks[0] = 1;   st.ticks[1] = -2;   st.ticks[2] = 100000; st.ticks[3] = -100000;
    st.gyro[0] = 16;   st.gyro[1] = -32;   st.gyro[2] = 492;
    st.vbat_mv = 23950U;
    st.temp[0] = 21;   st.temp[1] = 22;    st.temp[2] = 23;    st.temp[3] = 24;
    st.last_cmd_seq = 0x2AU;
    st.mcu_ms = 0x00123456UL;

    n = Protocol_PackStatus(buf, &st);
    CHECK(n == PROTO_STATUS_SIZE);
    CHECK(n == from_hex(GOLDEN_STATUS, golden));
    CHECK(memcmp(buf, golden, n) == 0);

    memset(&back, 0, sizeof(back));
    CHECK(Protocol_UnpackStatus(golden, n, &back) == 1U);
    CHECK(back.seq == st.seq);
    CHECK(back.flags == st.flags);
    CHECK(back.rpm[1] == -200);
    CHECK(back.ticks[2] == 100000);
    CHECK(back.ticks[3] == -100000);
    CHECK(back.gyro[2] == 492);
    CHECK(back.vbat_mv == 23950U);
    CHECK(back.temp[3] == 24);
    CHECK(back.last_cmd_seq == 0x2AU);
    CHECK(back.mcu_ms == 0x00123456UL);

    golden[5] ^= 0x01U;                                   /* corrupt a payload byte */
    CHECK(Protocol_UnpackStatus(golden, n, &back) == 0U);
    golden[5] ^= 0x01U;
    CHECK(Protocol_UnpackStatus(golden, n - 1U, &back) == 0U);   /* truncated */
}

static void test_parser(void)
{
    uint8_t frame[64];
    uint8_t stream[256];
    uint32_t n;
    uint32_t i;
    uint32_t m;
    Protocol_Parser p;
    uint32_t got;

    /* 1. one valid frame, fed byte by byte */
    Protocol_ParserInit(&p, 0);
    n = from_hex(GOLDEN_CMD_1, frame);
    got = 0U;
    for (i = 0U; i < n; i++) {
        got += (Protocol_ParserFeed(&p, frame[i]) != 0U) ? 1U : 0U;
        if (i + 1U < n) {
            CHECK(got == 0U);                 /* nothing before the last byte */
        }
    }
    CHECK(got == 1U);
    CHECK(p.cmd.seq == 1U);
    CHECK((p.cmd.flags & PROTO_CMD_FLAG_ENABLE) != 0U);
    CHECK(p.cmd.rpm[0] == 300);
    CHECK(p.cmd.rpm[1] == -120);
    CHECK(p.cmd.rpm[3] == 450);
    CHECK(p.good_frames == 1U);
    CHECK(p.bad_frames == 0U);

    /* 2. two frames with leading garbage, in one chunk */
    Protocol_ParserInit(&p, 0);
    stream[0] = 0x00U; stream[1] = 0x13U; stream[2] = 0x55U; stream[3] = 0xAAU; stream[4] = 0x55U;
    m = 5U;
    m += from_hex(GOLDEN_CMD_1, &stream[m]);
    m += from_hex(GOLDEN_CMD_2, &stream[m]);
    got = 0U;
    for (i = 0U; i < m; i++) {
        got += (Protocol_ParserFeed(&p, stream[i]) != 0U) ? 1U : 0U;
        if ((got == 1U) && (i + 1U < m)) {
            CHECK(p.cmd.seq == 1U);
        }
    }
    CHECK(got == 2U);
    CHECK(p.cmd.seq == 127U);
    CHECK(p.cmd.rpm[0] == -32768);
    CHECK(p.cmd.rpm[1] == 32767);

    /* 3. resync must resume at i+1: a corrupted frame whose payload holds the
          header must not hide the valid frame behind it */
    Protocol_ParserInit(&p, 0);
    {
        Protocol_Cmd cmd;

        cmd.seq = 9U;
        cmd.flags = PROTO_CMD_FLAG_ENABLE;
        cmd.rpm[0] = (int16_t)0x55AA;        /* little-endian bytes AA 55 */
        cmd.rpm[1] = 0; cmd.rpm[2] = 0; cmd.rpm[3] = 0;
        (void)Protocol_PackCmd(stream, &cmd);
        CHECK((stream[4] == PROTO_CMD_SYNC0) && (stream[5] == PROTO_CMD_SYNC1));
        stream[PROTO_CMD_SIZE - 1U] ^= 0xFFU;        /* break the CRC */
        m = from_hex(GOLDEN_CMD_1, &stream[PROTO_CMD_SIZE]);
        got = 0U;
        for (i = 0U; i < PROTO_CMD_SIZE + m; i++) {
            got += (Protocol_ParserFeed(&p, stream[i]) != 0U) ? 1U : 0U;
        }
        CHECK(got == 1U);
        CHECK(p.cmd.seq == 1U);
        CHECK(p.good_frames == 1U);
        CHECK(p.bad_frames >= 1U);
    }

    /* 4. clamp to the rotor rpm limit */
    Protocol_ParserInit(&p, 450);
    {
        Protocol_Cmd cmd;

        cmd.seq = 7U;
        cmd.flags = PROTO_CMD_FLAG_ENABLE;
        cmd.rpm[0] = 30000; cmd.rpm[1] = -30000; cmd.rpm[2] = 450; cmd.rpm[3] = -450;
        (void)Protocol_PackCmd(stream, &cmd);
        got = 0U;
        for (i = 0U; i < PROTO_CMD_SIZE; i++) {
            got += (Protocol_ParserFeed(&p, stream[i]) != 0U) ? 1U : 0U;
        }
        CHECK(got == 1U);
        CHECK(p.cmd.rpm[0] == 450);
        CHECK(p.cmd.rpm[1] == -450);
        CHECK(p.cmd.rpm[2] == 450);
        CHECK(p.cmd.rpm[3] == -450);
    }

    /* 5. random noise must never produce a frame or hang */
    Protocol_ParserInit(&p, 0);
    {
        uint32_t lcg = 0x12345678UL;

        got = 0U;
        for (i = 0U; i < 100000U; i++) {
            lcg = lcg * 1103515245UL + 12345UL;
            got += (Protocol_ParserFeed(&p, (uint8_t)(lcg >> 16)) != 0U) ? 1U : 0U;
        }
        /* A CRC16 false positive over 100k random bytes is very unlikely (~1e-5). */
        CHECK(got == 0U);
        CHECK(p.len < PROTO_CMD_SIZE);
    }
}

int main(void)
{
    test_crc();
    test_pack_cmd();
    test_pack_status();
    test_parser();

    if (failures == 0) {
        printf("test_protocol: ALL PASSED\n");
        return EXIT_SUCCESS;
    }
    printf("test_protocol: %d CHECK(s) FAILED\n", failures);
    return EXIT_FAILURE;
}
