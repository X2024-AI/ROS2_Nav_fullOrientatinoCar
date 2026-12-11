/**
 ******************************************************************************
 * @file    pid.c
 * @brief   PID控制器源文件
 ******************************************************************************
 */

#include "pid.h"
#include "stdlib.h"
#include "stdio.h"
#include "math.h"

/**
 * @brief  PID参数初始化
 * @param  pid: PID结构体指针
 * @param  Kp: 比例系数
 * @param  Ki: 积分系数
 * @param  Kd: 微分系数
 * @param  output_max: 输出上限
 * @param  output_min: 输出下限
 */
void PID_Init(PID_Controller_t *pid, float Kp, float Ki, float Kd, float output_max, float output_min)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;

    pid->target = 0;
    pid->current = 0;
    pid->last_current = 0;
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->derivative = 0;
    pid->output = 0;

    pid->output_max = output_max;
    pid->output_min = output_min;
    pid->integral_max = 30000;  // 积分限幅默认值

    /* Defaults = behaviour of the original firmware. The speed loop changes
       these in Motor_Control_Init(). */
    pid->deadband = 0.0f;
    pid->integral_term_max = 0.0f;
    pid->deriv_on_measurement = 0U;

    pid->mode = 0;  // 默认位置式PID
    pid->last_last_error = 0;  // 新增
}

/**
 * @brief  PID计算
 * @param  pid: PID结构体指针
 * @param  target: 目标值
 * @param  current: 当前值
 * @retval PID输出值
 */
float PID_Calc(PID_Controller_t *pid, float target, float current)
{
    float integral_term;

    pid->target = target;
    pid->current = current;
    pid->error = target - current;

    /* Deadband: only for loops that ask for it (the position loop). The original
       code applied POSITION_DEADBAND to every loop, which made the speed loop
       chatter and made low speeds impossible. */
    if ((pid->deadband > 0.0f) && (fabsf(pid->error) < pid->deadband))
    {
        pid->error = 0.0f;
        pid->integral = 0.0f;
        pid->output = 0.0f;
        pid->last_error = 0.0f;
        pid->last_last_error = 0.0f;
        pid->last_current = current;
        return 0.0f;
    }

    // 位置式PID
    if (pid->mode == 0) {
        // 积分项
        pid->integral += pid->error;

        // 积分限幅
        if (pid->integral > pid->integral_max) {
            pid->integral = pid->integral_max;
        } else if (pid->integral < -pid->integral_max) {
            pid->integral = -pid->integral_max;
        }

        // 微分项：对误差（原版）或对测量值（目标阶跃时无电流冲击）
        if (pid->deriv_on_measurement != 0U) {
            pid->derivative = -(current - pid->last_current);
        } else {
            pid->derivative = pid->error - pid->last_error;
        }

        /* The integral TERM can be limited separately (Ki * integral): with
           Ki = 1.0 the raw limit of 30000 left 15x more than the output range. */
        integral_term = pid->Ki * pid->integral;
        if (pid->integral_term_max > 0.0f) {
            if (integral_term > pid->integral_term_max) {
                integral_term = pid->integral_term_max;
            } else if (integral_term < -pid->integral_term_max) {
                integral_term = -pid->integral_term_max;
            }
        }

        // PID输出
        pid->output = pid->Kp * pid->error + integral_term + pid->Kd * pid->derivative;
    }
    // 增量式PID
	else {
			float delta_u = pid->Kp * (pid->error - pid->last_error)
										+ pid->Ki * pid->error
										+ pid->Kd * (pid->error - 2 * pid->last_error + pid->last_last_error);
				pid->output += delta_u;

    // 更新误差历史（新增）
    pid->last_last_error = pid->last_error;
    }

    // 输出限幅
    if (pid->output > pid->output_max) {
        pid->output = pid->output_max;
    } else if (pid->output < pid->output_min) {
        pid->output = pid->output_min;
    }

    // 更新上一次的误差
    pid->last_error = pid->error;
    pid->last_current = current;

    return pid->output;
}

/**
 * @brief  PID参数复位
 * @param  pid: PID结构体指针
 */
void PID_Reset(PID_Controller_t *pid)
{
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->derivative = 0;
    pid->output = 0;
		pid->last_last_error = 0;
}

/**
 * @brief  电机信息初始化
 * @param  motor: 电机信息结构体指针
 */
void Motor_Info_Init(Motor_Info_t *motor)
{
    motor->motor_id = 0;
    motor->angle = 0;
    motor->speed = 0;
    motor->current = 0;
    motor->temperature = 0;
    motor->total_angle = 0;
    motor->last_angle = 0;    motor->first_frame = 0;
}

/**
 * @brief  更新电机信息（解析CAN数据）
 * @param  motor: 电机信息结构体指针
 * @param  can_rx_data: CAN接收数据指针 (8字节)
 *
 * CAN数据格式 (0x201-0x204):
 * Byte0-1: 电机角度 (0-8191)
 * Byte2-3: 电机转速 (rpm)
 * Byte4-5: 实际电流
 * Byte6:   温度
 */
void Motor_Update(Motor_Info_t *motor, uint8_t *can_rx_data)
{
    int16_t angle_tmp;
    int16_t speed_tmp;
    int16_t current_tmp;

    angle_tmp = (int16_t)(can_rx_data[0] << 8 | can_rx_data[1]);
    speed_tmp = (int16_t)(can_rx_data[2] << 8 | can_rx_data[3]);
    current_tmp = (int16_t)(can_rx_data[4] << 8 | can_rx_data[5]);

    motor->angle = angle_tmp;
		//printf("Angle: %d\n", angle_tmp);
    motor->speed = speed_tmp;
    motor->current = current_tmp;
    motor->temperature = can_rx_data[6];

    // 计算累计角度 (用于位置控制)
    if (motor->first_frame == 0) {
        // 第一次初始化
    } else {
        int16_t delta_angle = motor->angle - motor->last_angle;

        // 处理角度突变（过零点）
        if (delta_angle > 4096) {
            delta_angle -= 8192;
        } else if (delta_angle < -4096) {
            delta_angle += 8192;
        }

        motor->total_angle += delta_angle;
    }

    motor->first_frame = 1;
    motor->last_angle = motor->angle;
}

/**
 * @brief  获取电机累计角度
 * @param  motor: 电机信息结构体指针
 * @retval 累计角度值
 */
int32_t Motor_Get_TotalAngle(Motor_Info_t *motor)
{
    return motor->total_angle;
}
