/**
  ******************************************************************************
  * @file    protocol.h
  * @brief   Wire protocol between the Intel NUC (ROS 2) and this firmware.
  *          Normative specification: docs/protocol.md (project root).
  *
  *          This module is HAL-free so it can be unit-tested on a PC with the
  *          same golden vectors as the Python side (omnicar_base/protocol.py).
  ******************************************************************************
  */
#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* CMD frame: NUC -> MCU */
#define PROTO_CMD_SYNC0              0xAAU
#define PROTO_CMD_SYNC1              0x55U
#define PROTO_CMD_SIZE               14U

/* STATUS frame: MCU -> NUC */
#define PROTO_STATUS_SYNC0           0x55U
#define PROTO_STATUS_SYNC1           0xAAU
#define PROTO_STATUS_SIZE            47U

#define PROTO_WHEELS                 4U
#define PROTO_GYRO_AXES              3U

/* CMD flags */
#define PROTO_CMD_FLAG_ENABLE        0x01U

/* STATUS flags */
#define PROTO_ST_RC_ONLINE           0x01U   /* DR16 remote is sending frames     */
#define PROTO_ST_RC_MODE             0x02U   /* 1: remote sticks, 0: host commands */
#define PROTO_ST_CMD_TIMEOUT         0x04U   /* no valid CMD within the timeout   */
#define PROTO_ST_IMU_OK              0x08U   /* BMI088 answered WHO_AM_I          */
#define PROTO_ST_CAN_FAULT           0x10U   /* motor feedback lost / CAN error   */
#define PROTO_ST_MOTORS_ENABLED      0x20U   /* wheel targets are being applied   */
#define PROTO_ST_PORT_OPEN           0x40U   /* host application has the port open (DTR) */
#define PROTO_ST_USB_CONFIG          0x80U   /* USB device enumerated and configured */

#define PROTO_CMD_SEQ_NONE           0xFFU

/* Wheel speed command, rotor rpm, wheel i == motor i == CAN ID 0x200 + i. */
typedef struct
{
  uint8_t  seq;
  uint8_t  flags;
  int16_t  rpm[PROTO_WHEELS];
} Protocol_Cmd;

/* Telemetry snapshot sent at 100 Hz. */
typedef struct
{
  uint8_t  seq;
  uint8_t  flags;
  int16_t  rpm[PROTO_WHEELS];        /* rotor rpm from the C620 ESCs            */
  int32_t  ticks[PROTO_WHEELS];      /* rotor ticks, 8192 per rotor revolution  */
  int16_t  gyro[PROTO_GYRO_AXES];    /* BMI088 raw, 16.384 LSB per deg/s        */
  uint16_t vbat_mv;                  /* battery voltage [mV]                    */
  int8_t   temp[PROTO_WHEELS];       /* C620 temperature [degC]                 */
  uint8_t  last_cmd_seq;             /* seq of the last accepted CMD, 0xFF none */
  uint32_t mcu_ms;                   /* HAL_GetTick() at snapshot time          */
} Protocol_Status;

/* Byte-stream parser state (single instance). */
typedef struct
{
  uint8_t  buf[PROTO_CMD_SIZE];
  uint8_t  len;
  int16_t  rpm_limit;                /* 0: no clamp */
  uint32_t good_frames;
  uint32_t bad_frames;               /* frames with a valid header but bad CRC  */
  Protocol_Cmd cmd;
} Protocol_Parser;

uint16_t Protocol_Crc16(const uint8_t *data, uint32_t len);
uint32_t Protocol_PackCmd(uint8_t *out, const Protocol_Cmd *cmd);
uint32_t Protocol_PackStatus(uint8_t *out, const Protocol_Status *st);
uint8_t  Protocol_UnpackStatus(const uint8_t *in, uint32_t len, Protocol_Status *st);
void    Protocol_ParserInit(Protocol_Parser *p, int16_t rpm_limit);
uint8_t  Protocol_ParserFeed(Protocol_Parser *p, uint8_t b);

#endif /* __PROTOCOL_H */
