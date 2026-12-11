/**
  ******************************************************************************
  * @file    battery.h
  * @brief   Battery voltage measurement (ADC3 channel 8 on PF10).
  ******************************************************************************
  */
#ifndef __BATTERY_H
#define __BATTERY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void     Battery_Init(void);
void     Battery_Update(void);          /* main loop, call as often as you like */
uint16_t Battery_GetMillivolt(void);

#ifdef __cplusplus
}
#endif

#endif /* __BATTERY_H */
