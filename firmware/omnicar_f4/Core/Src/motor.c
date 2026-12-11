#include "pid.h"
#include "motor.h"
#include "can.h"

// 外部声明
extern int32_t motor_target_position[4];  // 你要自己定义这个全局变量
uint8_t g_control_mode = CONTROL_MODE_POSITION;

// ===================== 全向轮 8 种运动 =====================
// 运动控制通用函数（自动识别位置/速度模式）
void OmniWheel_Move(MoveModeTypeDef mode, int32_t value)
{
    switch(mode)
    {
        //======== 正向运动（你给的4种）========
        case MOVE_FORWARD: // 前：1、4正转；2、3反转
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1,  value);
                Motor_Position_Ctrl(MOTOR2, -value);
                Motor_Position_Ctrl(MOTOR3, -value);
                Motor_Position_Ctrl(MOTOR4,  value);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1,  value);
                Motor_Speed_Ctrl(MOTOR2, -value);
                Motor_Speed_Ctrl(MOTOR3, -value);
                Motor_Speed_Ctrl(MOTOR4,  value);
            }
            break;

        case MOVE_RIGHT: // 右：1、2正转；3、4反转
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1,  value);
                Motor_Position_Ctrl(MOTOR2,  value);
                Motor_Position_Ctrl(MOTOR3, -value);
                Motor_Position_Ctrl(MOTOR4, -value);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1,  value);
                Motor_Speed_Ctrl(MOTOR2,  value);
                Motor_Speed_Ctrl(MOTOR3, -value);
                Motor_Speed_Ctrl(MOTOR4, -value);
            }
            break;

        case MOVE_RIGHT_FRONT_45: // 右前45：1正转，3反转，2/4不动
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1,  value);
                Motor_Position_Ctrl(MOTOR2,  0);
                Motor_Position_Ctrl(MOTOR3, -value);
                Motor_Position_Ctrl(MOTOR4,  0);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1,  value);
                Motor_Speed_Ctrl(MOTOR2,  0);
                Motor_Speed_Ctrl(MOTOR3, -value);
                Motor_Speed_Ctrl(MOTOR4,  0);
            }
            break;

        case ROTATE_CW: // 顺时针：全部正转
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1,  value);
                Motor_Position_Ctrl(MOTOR2,  value);
                Motor_Position_Ctrl(MOTOR3,  value);
                Motor_Position_Ctrl(MOTOR4,  value);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1,  value);
                Motor_Speed_Ctrl(MOTOR2,  value);
                Motor_Speed_Ctrl(MOTOR3,  value);
                Motor_Speed_Ctrl(MOTOR4,  value);
            }
            break;

        //======== 反向运动（对偶4种）========
        case MOVE_BACKWARD: // 后：1、4反转；2、3正转
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1, -value);
                Motor_Position_Ctrl(MOTOR2,  value);
                Motor_Position_Ctrl(MOTOR3,  value);
                Motor_Position_Ctrl(MOTOR4, -value);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1, -value);
                Motor_Speed_Ctrl(MOTOR2,  value);
                Motor_Speed_Ctrl(MOTOR3,  value);
                Motor_Speed_Ctrl(MOTOR4, -value);
            }
            break;

        case MOVE_LEFT: // 左：1、2反转；3、4正转
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1, -value);
                Motor_Position_Ctrl(MOTOR2, -value);
                Motor_Position_Ctrl(MOTOR3,  value);
                Motor_Position_Ctrl(MOTOR4,  value);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1, -value);
                Motor_Speed_Ctrl(MOTOR2, -value);
                Motor_Speed_Ctrl(MOTOR3,  value);
                Motor_Speed_Ctrl(MOTOR4,  value);
            }
            break;

        case MOVE_LEFT_BACK_45: // 左后45：1反转，3正转，2/4不动
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1, -value);
                Motor_Position_Ctrl(MOTOR2,  0);
                Motor_Position_Ctrl(MOTOR3,  value);
                Motor_Position_Ctrl(MOTOR4,  0);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1, -value);
                Motor_Speed_Ctrl(MOTOR2,  0);
                Motor_Speed_Ctrl(MOTOR3,  value);
                Motor_Speed_Ctrl(MOTOR4,  0);
            }
            break;

        case ROTATE_CCW: // 逆时针：全部反转
            if(g_control_mode == CONTROL_MODE_POSITION)
            {
                Motor_Position_Ctrl(MOTOR1, -value);
                Motor_Position_Ctrl(MOTOR2, -value);
                Motor_Position_Ctrl(MOTOR3, -value);
                Motor_Position_Ctrl(MOTOR4, -value);
            }
            else
            {
                Motor_Speed_Ctrl(MOTOR1, -value);
                Motor_Speed_Ctrl(MOTOR2, -value);
                Motor_Speed_Ctrl(MOTOR3, -value);
                Motor_Speed_Ctrl(MOTOR4, -value);
            }
            break;

        default:
            break;
    }
}