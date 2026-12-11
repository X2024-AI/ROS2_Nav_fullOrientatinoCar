#ifndef __MOTOR_CONTROL_H
#define __MOTOR_CONTROL_H

#include "main.h"

// 电机编号定义
#define MOTOR1 0
#define MOTOR2 1
#define MOTOR3 2
#define MOTOR4 3

// 控制模式定义
#define CONTROL_MODE_POSITION    0  // 位置模式
#define CONTROL_MODE_SPEED       1  // 速度模式

// 全局控制模式（你可以用遥控器 S1 切换）
extern uint8_t g_control_mode;

// 运动模式枚举
typedef enum {
    MOVE_FORWARD,        // 1. 前
    MOVE_BACKWARD,       // 5. 后（对偶）
    MOVE_RIGHT,          // 2. 右
    MOVE_LEFT,           // 6. 左（对偶）
    MOVE_RIGHT_FRONT_45, // 3. 右前45
    MOVE_LEFT_BACK_45,   // 7. 左后45（对偶）
    ROTATE_CW,           // 4. 顺时针
    ROTATE_CCW           // 8. 逆时针（对偶）
} MoveModeTypeDef;


// 全向轮运动控制（传入运动模式 + 目标位置）
void OmniWheel_Move(MoveModeTypeDef mode, int32_t move_step);

#endif