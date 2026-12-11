/**
  ******************************************************************************
  * @file    rc_monitor.h
  * @brief   DR16 remote presence detection (the DBUS decoder itself is rc.c).
  ******************************************************************************
  */
#ifndef __RC_MONITOR_H
#define __RC_MONITOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Call from the USART3 interrupt for every DBUS frame that arrived. */
void RC_NoteFrame(void);

/* 1 while DBUS frames arrive (younger than BOARD_RC_TIMEOUT_MS). */
uint8_t RC_IsOnline(void);

/* 1 if a DBUS frame has ever been received since reset. */
uint8_t RC_EverOnline(void);

#ifdef __cplusplus
}
#endif

#endif /* __RC_MONITOR_H */
