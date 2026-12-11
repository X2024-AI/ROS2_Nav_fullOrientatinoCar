/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */
#include "stdio.h"
#include "board_config.h"
#include "motor_status.h"

/* 全局变量定义 */
Motor_Info_t motor_info[MOTOR_NUM];
PID_Controller_t speed_pid[MOTOR_NUM];
PID_Controller_t position_pid[MOTOR_NUM];
Motor_Current_t motor_current;

/* CAN发送消息结构体 */
CAN_TxHeaderTypeDef tx_header;
uint8_t tx_data[8];
uint32_t tx_mailbox;

/* Motor / bus health (see motor_status.h). */
volatile uint8_t  g_can_fault = 1U;
volatile uint8_t  g_motor_online[MOTOR_NUM] = {0U, 0U, 0U, 0U};
static volatile uint32_t motor_feedback_tick[MOTOR_NUM] = {0U, 0U, 0U, 0U};
static volatile uint8_t  can_tx_fail_count = 0U;

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
  /* The generated code disables both automatic bus-off management and frame
     retransmission. Re-initialise with the safe settings before the bus is
     started below: the peripheral then recovers from bus-off by itself. */
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 配置CAN过滤器 */
  CAN_Filter_Config();

  /* 启动CAN */
  if (HAL_CAN_Start(&hcan1) != HAL_OK) {
      Error_Handler();
  }

  /* 激活CAN接收中断 */
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
      Error_Handler();
  }

  /* USER CODE END CAN1_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 14, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
/**
 * @brief  CAN过滤器配置
 * @note   配置CAN过滤器以接收电机反馈数据 (0x201-0x204)
 */
void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef s_filter_config;

    s_filter_config.FilterBank = 0;
    s_filter_config.FilterMode = CAN_FILTERMODE_IDMASK;
    s_filter_config.FilterScale = CAN_FILTERSCALE_32BIT;
    s_filter_config.FilterIdHigh = 0x0000;
    s_filter_config.FilterIdLow = 0x0000;
    s_filter_config.FilterMaskIdHigh = 0x0000;
    s_filter_config.FilterMaskIdLow = 0x0000;
    s_filter_config.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    s_filter_config.FilterActivation = ENABLE;
    s_filter_config.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &s_filter_config) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief  发送电机控制电流
 * @param  m1-m4: 四个电机的控制电流值 (-16384 ~ 16384)
 * @retval HAL_StatusTypeDef
 */
HAL_StatusTypeDef CAN_Send_Motor_Current(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    tx_header.StdId = CAN_ID_MOTOR_BASE;  // 0x200
    tx_header.DLC = 8;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;

    tx_data[0] = (uint8_t)(m1 >> 8);
    tx_data[1] = (uint8_t)(m1 & 0xFF);
    tx_data[2] = (uint8_t)(m2 >> 8);
    tx_data[3] = (uint8_t)(m2 & 0xFF);
    tx_data[4] = (uint8_t)(m3 >> 8);
    tx_data[5] = (uint8_t)(m3 & 0xFF);
    tx_data[6] = (uint8_t)(m4 >> 8);
    tx_data[7] = (uint8_t)(m4 & 0xFF);

    {
      HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &tx_mailbox);

      if (status == HAL_OK)
      {
        can_tx_fail_count = 0U;
      }
      else if (can_tx_fail_count < 255U)
      {
        can_tx_fail_count++;
      }
      return status;
    }
}

/**
 * @brief  处理CAN接收数据
 * @param  rx_data: 接收到的数据指针 (8字节)
 * @param  rx_id: CAN标准ID
 */
void CAN_Receive_Process(uint8_t *rx_data, uint32_t rx_id)
{
    uint8_t motor_index;

    switch (rx_id) {
        case CAN_ID_MOTOR1_FEEDBACK:
            motor_index = 0;
            break;
        case CAN_ID_MOTOR2_FEEDBACK:
            motor_index = 1;
            break;
        case CAN_ID_MOTOR3_FEEDBACK:
            motor_index = 2;
            break;
        case CAN_ID_MOTOR4_FEEDBACK:
            motor_index = 3;
            break;
        default:
            return;
    }

    motor_feedback_tick[motor_index] = HAL_GetTick();
    Motor_Update(&motor_info[motor_index], rx_data);
}

/**
  * @brief  Update the motor health flags (called from the 100 Hz control tick).
  *         A motor is "online" while its C620 feedback is younger than
  *         BOARD_MOTOR_TIMEOUT_MS. The fault flag is raised when a motor is
  *         lost, the bus is in the bus-off state, or CAN frames could not be
  *         queued five times in a row.
  */
void CAN_Motor_RefreshHealth(void)
{
    uint8_t i;
    uint8_t healthy = 1U;
    uint32_t now = HAL_GetTick();

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        uint8_t online = ((uint32_t)(now - motor_feedback_tick[i]) < BOARD_MOTOR_TIMEOUT_MS) ? 1U : 0U;

        g_motor_online[i] = online;
        if (online == 0U)
        {
            healthy = 0U;
        }
    }

    if ((CAN1->ESR & CAN_ESR_BOFF) != 0U)
    {
        healthy = 0U;
    }
    if (can_tx_fail_count >= 5U)
    {
        healthy = 0U;
    }
    g_can_fault = (healthy != 0U) ? 0U : 1U;
}

/**
 * @brief  电机速度闭环控制
 * @param  motor_index: 电机索引 (0-3)
 * @param  target_speed: 目标速度 (rpm)
 */
void Motor_Speed_Ctrl(uint8_t motor_index, int16_t target_speed)
{
    if (motor_index >= MOTOR_NUM) return;

    float pid_output = PID_Calc(&speed_pid[motor_index],
                                  (float)target_speed,
                                  (float)motor_info[motor_index].speed);

    // 电流环需要将速度环输出作为目标电流
    switch (motor_index) {
        case 0:
            motor_current.motor1_current = (int16_t)pid_output;
            break;
        case 1:
            motor_current.motor2_current = (int16_t)pid_output;
            break;
        case 2:
            motor_current.motor3_current = (int16_t)pid_output;
            break;
        case 3:
            motor_current.motor4_current = (int16_t)pid_output;
            break;
    }
}

/**
 * @brief  电机位置闭环控制
 * @param  motor_index: 电机索引 (0-3)
 * @param  target_position: 目标位置 (角度值)
 */
void Motor_Position_Ctrl(uint8_t motor_index, int32_t target_position)
{
    if (motor_index >= MOTOR_NUM) return;

    // 位置环输出作为速度环的目标
    float speed_target = PID_Calc(&position_pid[motor_index],
                                    (float)target_position,
                                    (float)Motor_Get_TotalAngle(&motor_info[motor_index]));
		
		// 调试打印
    Motor_Speed_Ctrl(motor_index, (int16_t)speed_target);
}

/**
 * @brief  直接发送电机电流控制值
 * @param  m1-m4: 四个电机的控制电流值
 */
void Motor_Current_Ctrl(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    motor_current.motor1_current = m1;
    motor_current.motor2_current = m2;
    motor_current.motor3_current = m3;
    motor_current.motor4_current = m4;
}

/* USER CODE END 1 */
