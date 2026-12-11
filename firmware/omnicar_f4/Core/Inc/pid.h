/**
 ******************************************************************************
 * @file    pid.h
 * @brief   PID控制器头文件
 ******************************************************************************
 */

#ifndef __PID_H__
#define __PID_H__
#define POSITION_DEADBAND  15   // 误差±10以内不动作

#include "main.h"



/* PID参数结构体 */
typedef struct {
    float Kp;        // 比例系数
    float Ki;        // 积分系数
    float Kd;        // 微分系数

    float target;    // 目标值
    float current;    // 当前值
    float error;      // 误差
    float last_error;    // 上一次误差
    float integral;       // 积分累计
    float derivative;     // 微分项
    float output;        // PID输出

    float output_max;    // 输出上限
    float output_min;    // 输出下限
    float integral_max;  // 积分限幅

    uint8_t mode;        // 0:位置式PID  1:增量式PID
		float last_last_error;  // 新增：上上次误差（用于增量式PID）
    /* Added for the host-link firmware (see board_config.h / main.c). */
    float last_current;           /* previous measurement (derivative on measurement) */
    float deadband;               /* 0: off. |error| below this -> output 0          */
    float integral_term_max;      /* 0: off. Clamp applied to Ki * integral           */
    uint8_t deriv_on_measurement; /* 1: derivative of the measurement                */
} PID_Controller_t;

/* 电机数据结构体 */
typedef struct {
    int16_t motor_id;        // 电机ID (1-8)
    int16_t angle;           // 机械角度 (0-8191)
    int16_t speed;           // 转速 (rpm)
    int16_t current;         // 实际电流
    int16_t temperature;     // 温度

    int32_t total_angle;     // 累计角度 (用于位置控制)
    int16_t last_angle;      // 上一次角度
    uint8_t first_frame;          /* no feedback received yet since reset */
} Motor_Info_t;

/* 电机控制数据结构体 */
typedef struct {
    int16_t give_current;    // 发送给电调的电流值
} Motor_Ctrl_t;

/* 函数声明 */
void PID_Init(PID_Controller_t *pid, float Kp, float Ki, float Kd, float output_max, float output_min);
float PID_Calc(PID_Controller_t *pid, float target, float current);
void PID_Reset(PID_Controller_t *pid);

void Motor_Info_Init(Motor_Info_t *motor);
void Motor_Update(Motor_Info_t *motor, uint8_t *can_rx_data);
int32_t Motor_Get_TotalAngle(Motor_Info_t *motor);

#endif /* __PID_H__ */
