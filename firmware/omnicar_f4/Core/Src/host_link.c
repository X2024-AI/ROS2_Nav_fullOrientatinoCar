/**
  ******************************************************************************
  * @file    host_link.c
  * @brief   Host link over USB CDC. See host_link.h.
  ******************************************************************************
  */

#include "host_link.h"
#include "board_config.h"
#include "bmi088.h"
#include "can.h"
#include "motor_status.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"

#define HOSTLINK_RX_RING_SIZE   1024U
#define HOSTLINK_RX_RING_MASK   (HOSTLINK_RX_RING_SIZE - 1U)

volatile uint32_t g_hostlink_rx_overruns = 0U;
volatile uint32_t g_hostlink_tx_frames = 0U;
volatile uint32_t g_hostlink_tx_busy = 0U;

/* Single producer (USB ISR) / single consumer (main loop) byte ring. */
static volatile uint8_t  rx_ring[HOSTLINK_RX_RING_SIZE];
static volatile uint16_t rx_head = 0U;
static volatile uint16_t rx_tail = 0U;

static Protocol_Parser parser;

/* Published by the main loop with interrupts masked, read by the control tick. */
static Protocol_Cmd   live_cmd;
static uint32_t       live_cmd_tick = 0U;
static uint8_t        have_cmd = 0U;

/* Written only by the control tick; copied by the main loop with IRQs masked. */
static Protocol_Status telemetry;
static uint8_t        status_seq = 0U;

static volatile uint8_t  port_open = 0U;
static volatile uint16_t battery_mv = 0U;
static uint32_t          last_status_tick = 0U;
static uint8_t           tx_buf[PROTO_STATUS_SIZE];

/**
  * @brief  Bring up the USB device stack (virtual COM port).
  */
void HostLink_Init(void)
{
  (void)memset(&live_cmd, 0, sizeof(live_cmd));
  live_cmd_tick = HAL_GetTick();

  Protocol_ParserInit(&parser, (int16_t)BOARD_WHEEL_RPM_LIMIT);

  MX_USB_Device_Init();
}

/**
  * @brief  USB ISR: append received bytes to the ring.
  */
void HostLink_RxPush(const uint8_t *data, uint32_t len)
{
  uint16_t head = rx_head;
  uint16_t tail = rx_tail;   /* read once: only the consumer changes it */
  uint32_t i;

  for (i = 0U; i < len; i++)
  {
    uint16_t next = (uint16_t)((head + 1U) & HOSTLINK_RX_RING_MASK);

    if (next == tail)
    {
      g_hostlink_rx_overruns++;
      break;
    }
    rx_ring[head] = data[i];
    head = next;
  }
  rx_head = head;            /* one atomic store publishes all the bytes */
}

/**
  * @brief  USB ISR: remember whether the host application has the port open.
  */
void HostLink_SetHostPortOpen(uint8_t open)
{
  port_open = (open != 0U) ? 1U : 0U;
}

/**
  * @brief  Make the last decoded CMD visible to the control tick.
  * @note   Main loop only (PRIMASK is known to be clear here).
  */
static void publish_cmd(void)
{
  __disable_irq();
  live_cmd = parser.cmd;
  live_cmd_tick = HAL_GetTick();
  have_cmd = 1U;
  __enable_irq();
}

/**
  * @brief  Consume the ring and feed the frame parser.
  * @note   Main loop only: the control tick never touches rx_tail or the parser.
  */
static void process_rx(void)
{
  while (rx_tail != rx_head)
  {
    uint8_t b = rx_ring[rx_tail];

    rx_tail = (uint16_t)((rx_tail + 1U) & HOSTLINK_RX_RING_MASK);
    if (Protocol_ParserFeed(&parser, b) != 0U)
    {
      publish_cmd();
    }
  }
}

const Protocol_Cmd *HostLink_GetCommand(void)
{
  return (const Protocol_Cmd *)&live_cmd;
}

uint32_t HostLink_CommandAgeMs(void)
{
  if (have_cmd == 0U)
  {
    return 0xFFFFFFFFU;
  }
  return (uint32_t)(HAL_GetTick() - live_cmd_tick);
}

/**
  * @brief  Control tick: take the telemetry snapshot that the main loop sends.
  * @param  flags: PROTO_ST_RC_ONLINE / PROTO_ST_RC_MODE / PROTO_ST_CMD_TIMEOUT /
  *                PROTO_ST_MOTORS_ENABLED as decided by the control loop.
  */
void HostLink_Snapshot(uint8_t flags)
{
  Protocol_Status *st = &telemetry;
  uint32_t i;

  st->seq = status_seq;
  status_seq++;

  for (i = 0U; i < PROTO_WHEELS; i++)
  {
    /* The CAN interrupt cannot preempt the TIM6 interrupt, so this is consistent. */
    st->rpm[i]   = motor_info[i].speed;
    st->ticks[i] = motor_info[i].total_angle;
    st->temp[i]  = (int8_t)motor_info[i].temperature;
  }

  if (BMI088_IsOk() != 0U)
  {
    flags |= PROTO_ST_IMU_OK;
    BMI088_ReadGyro(st->gyro);
  }
  else
  {
    st->gyro[0] = 0;
    st->gyro[1] = 0;
    st->gyro[2] = 0;
  }

  if (g_can_fault != 0U)
  {
    flags |= PROTO_ST_CAN_FAULT;
  }
  if (port_open != 0U)
  {
    flags |= PROTO_ST_PORT_OPEN;
  }
  if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED)
  {
    flags |= PROTO_ST_USB_CONFIG;
  }

  st->flags = flags;
  st->last_cmd_seq = (have_cmd != 0U) ? live_cmd.seq : PROTO_CMD_SEQ_NONE;
  st->mcu_ms = HAL_GetTick();
}

/**
  * @brief  Main loop: parse received bytes and send one STATUS frame per period.
  */
void HostLink_Service(void)
{
  uint32_t now = HAL_GetTick();

  process_rx();

  if ((uint32_t)(now - last_status_tick) >= BOARD_STATUS_PERIOD_MS)
  {
    Protocol_Status st;

    last_status_tick = now;
    if (CDC_IsTransmitBusy_FS() != 0U)
    {
      g_hostlink_tx_busy++;
      return;
    }

    __disable_irq();
    st = *(Protocol_Status *)&telemetry;
    __enable_irq();

    st.vbat_mv = battery_mv;
    (void)Protocol_PackStatus(tx_buf, &st);
    if (CDC_Transmit_FS(tx_buf, (uint16_t)sizeof(tx_buf)) == USBD_OK)
    {
      g_hostlink_tx_frames++;
    }
  }
}

/**
  * @brief  Main loop: latest battery voltage for the next STATUS frame.
  */
void HostLink_SetBatteryMv(uint16_t mv)
{
  battery_mv = mv;
}
