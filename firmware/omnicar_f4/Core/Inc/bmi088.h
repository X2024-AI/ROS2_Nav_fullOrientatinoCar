/**
  ******************************************************************************
  * @file    bmi088.h
  * @brief   Onboard BMI088 gyroscope of the RoboMaster Development Board Type C.
  *
  *          SPI1 (mode 3): SCK PB3, MOSI PA7, MISO PB4, gyro chip select PB0.
  *          Only the gyro is used (yaw fusion on the ROS side); raw values are
  *          forwarded to the host, 16.384 LSB per deg/s at +/-2000 deg/s.
  ******************************************************************************
  */
#ifndef __BMI088_H
#define __BMI088_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Call once at start-up (takes ~120 ms because of the sensor reset time). */
uint8_t BMI088_Init(void);

/* 1 when the gyro answered WHO_AM_I and accepted its configuration. */
uint8_t BMI088_IsOk(void);

/* Call from the 1 kHz TIM6 tick: read and accumulate one sample. */
void BMI088_Tick(void);

/* Average of the samples accumulated since the previous call (raw LSB).
 * Returns 0 on all axes when the sensor is not available. */
void BMI088_ReadGyro(int16_t gyro[3]);

/* Debug counters (Keil watch window). */
extern volatile uint32_t g_bmi088_spi_errors;

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H */
