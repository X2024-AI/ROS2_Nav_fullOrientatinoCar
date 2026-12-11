/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pid.h"
#include "usart.h"
#include "rc.h"
#include "math.h"
#include <stdlib.h>
#include "motor.h"
#include "board_config.h"
#include "host_link.h"
#include "rc_monitor.h"
#include "bmi088.h"
#include "battery.h"
#include "motor_status.h"
#include "usb_device.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
int16_t motor0_speed;
/* PID控制周期计数器 */
uint16_t pid_control_counter = 0;
uint32_t debug_dma_ndtr = 0;  // 调试用：看DMA剩余计数

/* 控制模式: 0=速度模式, 1=位置模式 */
uint8_t control_mode = 0;
uint8_t idx = 1;
float kix = 0.0f;
float kpx = 0.0f;
float kdx = 0.0f;

int16_t ch3 = 0;
uint8_t isReceived = 0;

int32_t motorx_speed;
int32_t motorx_current;
int32_t motorx_integral;
int32_t motorx_error;
int32_t motorx_derivative;
int32_t motorx_output;

extern uint8_t g_control_mode;

/* ---------------- drive mode and host-link state (control interrupt only) ---------------- */
typedef enum
{
    DRIVE_STOP = 0,     /* motors released (remote lost while in remote mode) */
    DRIVE_HOST = 1,     /* wheel targets come from the NUC over USB           */
    DRIVE_RC   = 2      /* wheel targets come from the DR16 sticks            */
} DriveModeTypeDef;

static volatile uint8_t  g_app_ready = 0U;   /* main() finished initialising */
static DriveModeTypeDef  g_drive_mode = DRIVE_STOP;
static uint8_t           mode_candidate = 0U;
static uint8_t           mode_candidate_count = 0U;
static uint32_t          mode_stop_until_tick = 0U;
static uint8_t           g_host_timeout = 0U;
static uint8_t           g_motors_enabled = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Motor_Control_Init();
static void DriveMode_Update(void);
static void WheelTargets_Stop(uint8_t coast);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_TIM6_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 电机控制初始化 */
  Motor_Control_Init();

  /* 遥控器初始化 */
  RC_Init();

  /* Host link: onboard gyro, battery ADC, USB virtual COM port. */
  (void)BMI088_Init();
  Battery_Init();
  HostLink_Init();
  HostLink_SetBatteryMv(Battery_GetMillivolt());

  /* The TIM6 interrupt was already running: from now on it may drive motors. */
  g_app_ready = 1U;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		// 实时读取 DMA 剩余计数
    //debug_dma_ndtr = DMA1_Stream1->NDTR;
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    HostLink_Service();                        /* parse CMD frames, send STATUS at 100 Hz */
    Battery_Update();
    HostLink_SetBatteryMv(Battery_GetMillivolt());
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  /* The board carries a 12 MHz crystal on PH0/PH1 (same tree as DJI's template
     for this board): HSE / 6 * 168 / 2 = 168 MHz core clock and PLLQ / 7 = an
     exact 48 MHz USB clock. The internal HSI (+/-1 %) is not accurate enough for
     USB (the USB clock must stay within +/-0.25 %). AHB/APB clocks are the same
     as before, so CAN, DBUS and the control loop timings are unchanged. */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    /* Fallback if the crystal does not start: same peripheral clocks, but the
       USB clock is then derived from HSI and the host may not enumerate. */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSEState = RCC_HSE_OFF;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
  * @brief  电机控制初始化
  */
void Motor_Control_Init(void)
{
    /* 初始化电机信息 */
    for (int i = 0; i < MOTOR_NUM; i++) {
        Motor_Info_Init(&motor_info[i]);
    }

    /* Speed loop: ONE parameter set for all four motors.
     * Kp/Ki/Kd: the values that worked for motors 1, 3 and 4 of the remote-control
     * firmware (see board_config.h). New in this firmware:
     *  - no 15 rpm deadband (the host needs smooth low speeds),
     *  - the integral TERM is limited to BOARD_SPEED_INTEG_MAX (no wind-up),
     *  - the derivative acts on the measurement (no current kick on target steps). */
    for (int i = 0; i < MOTOR_NUM; i++) {
        PID_Init(&speed_pid[i], BOARD_SPEED_KP, BOARD_SPEED_KI, BOARD_SPEED_KD,
                 BOARD_SPEED_OUT_MAX, -BOARD_SPEED_OUT_MAX);
        speed_pid[i].mode = 0;  /* positional PID */
        speed_pid[i].deadband = 0.0f;
        speed_pid[i].integral_term_max = BOARD_SPEED_INTEG_MAX;
        speed_pid[i].deriv_on_measurement = 1U;
    }

    /* Position loop (remote control, s1 up): unchanged gains for all motors. */
    for (int i = 0; i < MOTOR_NUM; i++) {
        PID_Init(&position_pid[i], 0.2f, 0.0f, 0.01f, 500.0f, -500.0f);
        position_pid[i].mode = 0;  /* positional PID */
        position_pid[i].deadband = (float)POSITION_DEADBAND;
    }

    /* Debug helpers (unchanged): gains of motor 1 for the Keil watch window. */
    kix = speed_pid[idx].Ki;
    kpx = speed_pid[idx].Kp;
    kdx = speed_pid[idx].Kd;
}

/**
  * @brief  PID控制任务 (在定时器中断中调用)
  */

void PID_Control_Task(void)
{
    uint8_t i;
    uint8_t flags;

    pid_control_counter++;

    /* Run once every 10 timer ticks (about 100 Hz). */
    if (pid_control_counter < 10U) {
        return;
    }
    pid_control_counter = 0U;

    CAN_Motor_RefreshHealth();
    DriveMode_Update();

    g_motors_enabled = 0U;
    g_host_timeout = 0U;

    if ((int32_t)(HAL_GetTick() - mode_stop_until_tick) < 0)
    {
        /* Stop window after every mode change. */
        WheelTargets_Stop(0U);
    }
    else if (g_can_fault != 0U)
    {
        /* A motor stopped answering or the CAN bus is in error state. */
        WheelTargets_Stop(1U);
    }
    else
    {
        switch (g_drive_mode)
        {
            case DRIVE_HOST:
            {
                const Protocol_Cmd *cmd = HostLink_GetCommand();
                uint32_t age = HostLink_CommandAgeMs();
                uint8_t valid = 0U;

                if ((age < BOARD_CMD_TIMEOUT_MS) && ((cmd->flags & PROTO_CMD_FLAG_ENABLE) != 0U))
                {
                    valid = 1U;
                }

                if (valid != 0U)
                {
#if (BOARD_DEBUG_MOTORS_DISABLE == 0)
                    for (i = 0U; i < MOTOR_NUM; i++)
                    {
                        Motor_Speed_Ctrl(i, cmd->rpm[i]);
                    }
#endif
                    g_motors_enabled = 1U;
                }
                else if ((age < (uint32_t)(BOARD_CMD_TIMEOUT_MS + BOARD_BRAKE_HOLD_MS)) &&
                         (age != 0xFFFFFFFFU))
                {
                    /* Host just went silent or cleared ENABLE (e-stop): hold still. */
                    WheelTargets_Stop(0U);
                    g_host_timeout = 1U;
                }
                else
                {
                    /* Host silent for longer: release the motors. */
                    WheelTargets_Stop(1U);
                    g_host_timeout = 1U;
                }
                g_control_mode = CONTROL_MODE_SPEED;
                break;
            }

            case DRIVE_RC:
            {
                /* Legacy remote-control mixer: behaviour of the original firmware. */
                int16_t rc_ch0 = (int16_t)(rc_ctl.rc.ch0 - RC_CH_MID);   /* right stick L/R : strafe   */
                int16_t rc_ch1 = (int16_t)(rc_ctl.rc.ch1 - RC_CH_MID);   /* right stick U/D : forward  */
                int16_t rc_ch2 = (int16_t)(rc_ctl.rc.ch2 - RC_CH_MID);   /* left stick L/R  : rotate   */
                int16_t rc_ch3 = (int16_t)(rc_ctl.rc.ch3 - RC_CH_MID);   /* left stick U/D  : diagonal */
                int32_t motor1, motor2, motor3, motor4;
                int32_t scale;

                if (abs(rc_ch0) < 50) rc_ch0 = 0;
                if (abs(rc_ch1) < 50) rc_ch1 = 0;
                if (abs(rc_ch2) < 50) rc_ch2 = 0;
                if (abs(rc_ch3) < 50) rc_ch3 = 0;

                motor1 =  rc_ch1 + rc_ch0 + rc_ch2 + rc_ch3;
                motor2 = -rc_ch1 + rc_ch0 + rc_ch2;
                motor3 = -rc_ch1 - rc_ch0 + rc_ch2 - rc_ch3;
                motor4 =  rc_ch1 - rc_ch0 + rc_ch2;

                /* rotor encoder ticks for position mode, rotor rpm for speed mode */
                scale = (rc_ctl.rc.s1 == SW_UP) ? (8 * 19) : 5;
                motor1 *= scale;
                motor2 *= scale;
                motor3 *= scale;
                motor4 *= scale;

                switch (rc_ctl.rc.s1)
                {
                    case SW_UP:
                        /* s1 up: sticks control the target POSITION */
                        g_control_mode = CONTROL_MODE_POSITION;
                        Motor_Position_Ctrl(MOTOR1, motor1);
                        Motor_Position_Ctrl(MOTOR2, motor2);
                        Motor_Position_Ctrl(MOTOR3, motor3);
                        Motor_Position_Ctrl(MOTOR4, motor4);
                        break;

                    case SW_MID:
                        /* s1 middle: sticks control the target SPEED */
                        g_control_mode = CONTROL_MODE_SPEED;
                        Motor_Speed_Ctrl(MOTOR1, (int16_t)motor1);
                        Motor_Speed_Ctrl(MOTOR2, (int16_t)motor2);
                        Motor_Speed_Ctrl(MOTOR3, (int16_t)motor3);
                        Motor_Speed_Ctrl(MOTOR4, (int16_t)motor4);
                        break;

                    case SW_DOWN:
                    default:
                        /* s1 down: stop */
                        Motor_Current_Ctrl(0, 0, 0, 0);
                        break;
                }
                g_motors_enabled = (rc_ctl.rc.s1 == SW_DOWN) ? 0U : 1U;
                break;
            }

            case DRIVE_STOP:
            default:
                WheelTargets_Stop(1U);
                g_control_mode = CONTROL_MODE_SPEED;
                break;
        }
    }

    /* Send the CAN frame with the four current set-points. */
    (void)CAN_Send_Motor_Current(
        motor_current.motor1_current,
        motor_current.motor2_current,
        motor_current.motor3_current,
        motor_current.motor4_current
    );

    /* Telemetry snapshot for the host (sent by the main loop at 100 Hz). */
    flags = 0U;
    if (RC_IsOnline() != 0U)
    {
        flags |= PROTO_ST_RC_ONLINE;
    }
    if (g_drive_mode == DRIVE_RC)
    {
        flags |= PROTO_ST_RC_MODE;
    }
    if (g_host_timeout != 0U)
    {
        flags |= PROTO_ST_CMD_TIMEOUT;
    }
    if (g_motors_enabled != 0U)
    {
        flags |= PROTO_ST_MOTORS_ENABLED;
    }
    HostLink_Snapshot(flags);
}

/**
  * @brief  Decide who commands the motors (debounced, called at 100 Hz).
  *         BOARD_USE_REMOTE == 0 (this car, no DR16) -> always host (USB)
  *         DR16 switch s2 up            -> host (USB)
  *         s2 middle / down             -> remote sticks (legacy behaviour by s1)
  *         remote off, never seen       -> host
  *         remote off, was in host mode -> stay in host mode (the USB timeout protects)
  *         remote off, was in RC mode   -> stop
  */
static void DriveMode_Update(void)
{
    uint8_t req;
    uint8_t i;

#if (BOARD_USE_REMOTE == 0)
    /* No DR16 on this car: the NUC commands it over USB, always. */
    req = (uint8_t)DRIVE_HOST;
#else
    if (RC_IsOnline() != 0U)
    {
        req = (rc_ctl.rc.s2 == SW_UP) ? (uint8_t)DRIVE_HOST : (uint8_t)DRIVE_RC;
    }
    else if (RC_EverOnline() == 0U)
    {
        req = (uint8_t)DRIVE_HOST;
    }
    else
    {
        req = (g_drive_mode == DRIVE_HOST) ? (uint8_t)DRIVE_HOST : (uint8_t)DRIVE_STOP;
    }
#endif

    if (req == (uint8_t)g_drive_mode)
    {
        mode_candidate = req;
        mode_candidate_count = 0U;
        return;
    }
    if (req != mode_candidate)
    {
        mode_candidate = req;
        mode_candidate_count = 1U;
        return;
    }
    mode_candidate_count++;
    if (mode_candidate_count < BOARD_MODE_DEBOUNCE_FRAMES)
    {
        return;
    }

    /* Mode accepted: every transition passes through a stop with a clean PID. */
    g_drive_mode = (DriveModeTypeDef)mode_candidate;
    mode_candidate_count = 0U;
    mode_stop_until_tick = (uint32_t)(HAL_GetTick() + BOARD_MODE_STOP_MS);
    for (i = 0U; i < MOTOR_NUM; i++)
    {
        PID_Reset(&speed_pid[i]);
        PID_Reset(&position_pid[i]);
    }
}

/**
  * @brief  Command zero motion on all wheels.
  * @param  coast: 0 = hold zero wheel speed (speed loop brakes, integrator kept)
  *                1 = release the motors (zero current) and reset the controllers
  */
static void WheelTargets_Stop(uint8_t coast)
{
    uint8_t i;

    if (coast != 0U)
    {
        Motor_Current_Ctrl(0, 0, 0, 0);
        for (i = 0U; i < MOTOR_NUM; i++)
        {
            PID_Reset(&speed_pid[i]);
            PID_Reset(&position_pid[i]);
        }
    }
    else
    {
        for (i = 0U; i < MOTOR_NUM; i++)
        {
            Motor_Speed_Ctrl(i, 0);
        }
    }
}

/**
  * @brief  CAN接收回调函数
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
        /* 处理电机反馈数据 */
        CAN_Receive_Process(rx_data, rx_header.StdId);
    }
}

/**
  * @brief  定时器周期回调函数
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim6) {
        if (g_app_ready == 0U) {
            return;            /* the timer starts before the application is initialised */
        }
        BMI088_Tick();         /* 1 kHz gyro sampling and averaging */
        PID_Control_Task();
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
