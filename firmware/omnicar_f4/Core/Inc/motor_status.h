/**
  ******************************************************************************
  * @file    motor_status.h
  * @brief   Health flags of the four CAN motors (defined in can.c).
  ******************************************************************************
  */
#ifndef __MOTOR_STATUS_H
#define __MOTOR_STATUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "can.h"

/* 1 when at least one motor stopped sending feedback or the CAN bus is in error. */
extern volatile uint8_t  g_can_fault;

/* 1 while motor feedback arrived within BOARD_MOTOR_TIMEOUT_MS. */
extern volatile uint8_t  g_motor_online[MOTOR_NUM];

/* Refreshed by CAN_Receive_Process(), checked by the control tick. */
void CAN_Motor_RefreshHealth(void);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_STATUS_H */
