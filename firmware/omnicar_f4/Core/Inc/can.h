/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file contains all the function prototypes for
  *          the can.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include "pid.h"
/* USER CODE END Includes */

extern CAN_HandleTypeDef hcan1;

/* USER CODE BEGIN Private defines */
/* CAN��ض��� */
#define CAN_ID_MOTOR_BASE      0x200   // ���͵������ָ���CAN ID
#define CAN_ID_MOTOR1_FEEDBACK 0x201   // ���1����ID
#define CAN_ID_MOTOR2_FEEDBACK 0x202   // ���2����ID
#define CAN_ID_MOTOR3_FEEDBACK 0x203   // ���3����ID
#define CAN_ID_MOTOR4_FEEDBACK 0x204   // ���4����ID

/* ������� */
#define MOTOR_NUM  4

/* ������Ƶ����ṹ�� */
typedef struct {
    int16_t motor1_current;
    int16_t motor2_current;
    int16_t motor3_current;
    int16_t motor4_current;
} Motor_Current_t;
/* USER CODE END Private defines */

void MX_CAN1_Init(void);

/* USER CODE BEGIN Prototypes */
/* �ⲿ�������� */
extern CAN_HandleTypeDef hcan1;
extern Motor_Info_t motor_info[MOTOR_NUM];
extern PID_Controller_t speed_pid[MOTOR_NUM];
extern PID_Controller_t position_pid[MOTOR_NUM];
extern Motor_Current_t motor_current;

/* �������� */
void MX_CAN1_Init(void);
void CAN_Filter_Config(void);
HAL_StatusTypeDef CAN_Send_Motor_Current(int16_t m1, int16_t m2, int16_t m3, int16_t m4);
void CAN_Receive_Process(uint8_t *rx_data, uint32_t rx_id);

void Motor_Speed_Ctrl(uint8_t motor_index, int16_t target_speed);
void Motor_Position_Ctrl(uint8_t motor_index, int32_t target_position);
void Motor_Current_Ctrl(int16_t m1, int16_t m2, int16_t m3, int16_t m4);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

