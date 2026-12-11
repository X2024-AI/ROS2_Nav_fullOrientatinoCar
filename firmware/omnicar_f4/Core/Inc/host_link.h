/**
  ******************************************************************************
  * @file    host_link.h
  * @brief   Link between the host (Intel NUC, ROS 2) and the control loop.
  *
  *          Transport: USB CDC virtual COM port. Received CMD bytes are pushed
  *          by the USB interrupt into a lock-free ring and parsed by the main
  *          loop; STATUS telemetry is snapshotted by the 100 Hz control tick
  *          and sent by the main loop. See docs/protocol.md.
  ******************************************************************************
  */
#ifndef __HOST_LINK_H
#define __HOST_LINK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "protocol.h"

/* ---------------- call contexts ----------------
 * USB ISR        : HostLink_RxPush, HostLink_SetHostPortOpen
 * main loop      : HostLink_Init, HostLink_Service, HostLink_SetBatteryMv
 * control tick   : HostLink_GetCommand, HostLink_CommandAgeMs, HostLink_Snapshot
 *                  (TIM6 interrupt, ~101 Hz)
 */

void HostLink_Init(void);

/* USB interrupt context (usbd_cdc_if.c) */
void HostLink_RxPush(const uint8_t *data, uint32_t len);
void HostLink_SetHostPortOpen(uint8_t open);

/* Main loop */
void HostLink_Service(void);
void HostLink_SetBatteryMv(uint16_t mv);

/* Control tick */
const Protocol_Cmd *HostLink_GetCommand(void);
uint32_t HostLink_CommandAgeMs(void);
void HostLink_Snapshot(uint8_t flags);

/* Debug counters (Keil watch window) */
extern volatile uint32_t g_hostlink_rx_overruns;
extern volatile uint32_t g_hostlink_tx_frames;
extern volatile uint32_t g_hostlink_tx_busy;

#ifdef __cplusplus
}
#endif

#endif /* __HOST_LINK_H */
