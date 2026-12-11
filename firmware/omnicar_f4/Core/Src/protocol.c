/**
  ******************************************************************************
  * @file    protocol.c
  * @brief   Wire protocol pack/unpack (HAL-free). See protocol.h.
  *
  * All multi-byte fields are little-endian. CRC16-CCITT-FALSE: poly 0x1021,
  * init 0xFFFF, no reflection, no final XOR (check value of "123456789" is
  * 0x29B1). The CRC covers every byte of the frame before the CRC field and
  * is transmitted low byte first.
  ******************************************************************************
  */

#include "protocol.h"

/* ---------------- private helpers ---------------- */

static void proto_put_u16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void proto_put_u32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static uint16_t proto_get_u16(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t proto_get_u32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t proto_get_s16(const uint8_t *p)
{
  return (int16_t)proto_get_u16(p);
}

static int32_t proto_get_s32(const uint8_t *p)
{
  return (int32_t)proto_get_u32(p);
}

static int16_t proto_limit(int16_t v, int16_t lim)
{
  if (lim <= 0)
  {
    return v;
  }
  if (v > lim)
  {
    return lim;
  }
  if (v < (int16_t)-lim)
  {
    return (int16_t)-lim;
  }
  return v;
}

/* ---------------- public API ---------------- */

/**
  * @brief  CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF).
  */
uint16_t Protocol_Crc16(const uint8_t *data, uint32_t len)
{
  uint16_t crc = 0xFFFFU;
  uint32_t i;
  uint8_t  bit;

  for (i = 0U; i < len; i++)
  {
    crc ^= (uint16_t)((uint16_t)data[i] << 8);
    for (bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1) ^ 0x1021U);
      }
      else
      {
        crc = (uint16_t)(crc << 1);
      }
    }
  }
  return crc;
}

/**
  * @brief  Serialize a CMD frame (also used by the PC-side unit test).
  * @retval number of bytes written (PROTO_CMD_SIZE)
  */
uint32_t Protocol_PackCmd(uint8_t *out, const Protocol_Cmd *cmd)
{
  uint32_t i;

  out[0] = PROTO_CMD_SYNC0;
  out[1] = PROTO_CMD_SYNC1;
  out[2] = cmd->seq;
  out[3] = cmd->flags;
  for (i = 0U; i < PROTO_WHEELS; i++)
  {
    proto_put_u16(&out[4U + (2U * i)], (uint16_t)cmd->rpm[i]);
  }
  proto_put_u16(&out[PROTO_CMD_SIZE - 2U], Protocol_Crc16(out, PROTO_CMD_SIZE - 2U));
  return PROTO_CMD_SIZE;
}

/**
  * @brief  Serialize a STATUS frame.
  * @retval number of bytes written (PROTO_STATUS_SIZE)
  */
uint32_t Protocol_PackStatus(uint8_t *out, const Protocol_Status *st)
{
  uint32_t i;
  uint16_t crc;

  out[0] = PROTO_STATUS_SYNC0;
  out[1] = PROTO_STATUS_SYNC1;
  out[2] = st->seq;
  out[3] = st->flags;

  for (i = 0U; i < PROTO_WHEELS; i++)
  {
    proto_put_u16(&out[4U + (2U * i)], (uint16_t)st->rpm[i]);
  }
  for (i = 0U; i < PROTO_WHEELS; i++)
  {
    proto_put_u32(&out[12U + (4U * i)], (uint32_t)st->ticks[i]);
  }
  for (i = 0U; i < PROTO_GYRO_AXES; i++)
  {
    proto_put_u16(&out[28U + (2U * i)], (uint16_t)st->gyro[i]);
  }
  proto_put_u16(&out[34], st->vbat_mv);
  for (i = 0U; i < PROTO_WHEELS; i++)
  {
    out[36U + i] = (uint8_t)st->temp[i];
  }
  out[40] = st->last_cmd_seq;
  proto_put_u32(&out[41], st->mcu_ms);

  crc = Protocol_Crc16(out, PROTO_STATUS_SIZE - 2U);
  proto_put_u16(&out[PROTO_STATUS_SIZE - 2U], crc);
  return PROTO_STATUS_SIZE;
}

/**
  * @brief  Parse a STATUS frame (used by the PC-side unit test).
  * @retval 1 if the frame is valid
  */
uint8_t Protocol_UnpackStatus(const uint8_t *in, uint32_t len, Protocol_Status *st)
{
  uint32_t i;

  if ((len < PROTO_STATUS_SIZE) || (in[0] != PROTO_STATUS_SYNC0) || (in[1] != PROTO_STATUS_SYNC1))
  {
    return 0U;
  }
  if (Protocol_Crc16(in, PROTO_STATUS_SIZE - 2U) != proto_get_u16(&in[PROTO_STATUS_SIZE - 2U]))
  {
    return 0U;
  }

  st->seq   = in[2];
  st->flags = in[3];
  for (i = 0U; i < PROTO_WHEELS; i++)
  {
    st->rpm[i]   = proto_get_s16(&in[4U + (2U * i)]);
    st->ticks[i] = proto_get_s32(&in[12U + (4U * i)]);
    st->temp[i]  = (int8_t)in[36U + i];
  }
  for (i = 0U; i < PROTO_GYRO_AXES; i++)
  {
    st->gyro[i] = proto_get_s16(&in[28U + (2U * i)]);
  }
  st->vbat_mv      = proto_get_u16(&in[34]);
  st->last_cmd_seq = in[40];
  st->mcu_ms       = proto_get_u32(&in[41]);
  return 1U;
}

/**
  * @brief  Reset the CMD parser.
  * @param  rpm_limit: wheel commands are clamped to +/- rpm_limit (0: off)
  */
void Protocol_ParserInit(Protocol_Parser *p, int16_t rpm_limit)
{
  (void)memset(p, 0, sizeof(*p));
  p->rpm_limit = rpm_limit;
}

/**
  * @brief  Feed one received byte.
  * @retval 1 when a complete, CRC-valid CMD frame has been stored in p->cmd.
  *
  * The parser keeps a sliding window of PROTO_CMD_SIZE bytes. When the window
  * is full but is not a valid frame, the OLDEST byte is dropped, so scanning
  * resumes one byte later (i+1). Restarting at the next header byte instead
  * would fail because the header pattern also occurs inside int16 payloads.
  */
uint8_t Protocol_ParserFeed(Protocol_Parser *p, uint8_t b)
{
  uint8_t got = 0U;
  uint32_t i;

  if (p->len < PROTO_CMD_SIZE)
  {
    p->buf[p->len] = b;
    p->len++;
  }

  if (p->len == PROTO_CMD_SIZE)
  {
    if ((p->buf[0] == PROTO_CMD_SYNC0) && (p->buf[1] == PROTO_CMD_SYNC1) &&
        (Protocol_Crc16(p->buf, PROTO_CMD_SIZE - 2U) == proto_get_u16(&p->buf[PROTO_CMD_SIZE - 2U])))
    {
      p->cmd.seq   = p->buf[2];
      p->cmd.flags = p->buf[3];
      for (i = 0U; i < PROTO_WHEELS; i++)
      {
        p->cmd.rpm[i] = proto_limit(proto_get_s16(&p->buf[4U + (2U * i)]), p->rpm_limit);
      }
      p->good_frames++;
      p->len = 0U;          /* frame consumed: the next byte starts a new window */
      got = 1U;
    }
    else
    {
      if ((p->buf[0] == PROTO_CMD_SYNC0) && (p->buf[1] == PROTO_CMD_SYNC1))
      {
        p->bad_frames++;    /* a header that failed the CRC */
      }
      (void)memmove(p->buf, &p->buf[1], PROTO_CMD_SIZE - 1U);
      p->len = PROTO_CMD_SIZE - 1U;
    }
  }

  return got;
}
