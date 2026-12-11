/**
  ******************************************************************************
  * @file    battery.c
  * @brief   Battery voltage measurement. See battery.h.
  *
  *          RoboMaster Development Board Type C: VCC_BAT -> 200k --+- 22k -> GND,
  *          the tap (PF10 / ADC3_IN8) is clamped by a BAV99 diode pair.
  *          V_bat = V_adc * (200k + 22k) / 22k = V_adc * 10.09.
  ******************************************************************************
  */

#include "battery.h"
#include "board_config.h"

#define BATTERY_ADC_POLLS_MS       50U     /* one filtered value every 50 ms  */
#define BATTERY_ADC_SAMPLES        8U      /* samples averaged per value      */

static ADC_HandleTypeDef hadc3;
static uint16_t battery_mv = 0U;
static uint32_t last_poll_tick = 0U;

/**
  * @brief  One software-triggered conversion (blocking, ~20 us).
  */
static uint16_t battery_adc_read_raw(void)
{
  if (HAL_ADC_Start(&hadc3) != HAL_OK)
  {
    return 0U;
  }
  if (HAL_ADC_PollForConversion(&hadc3, 2U) != HAL_OK)
  {
    (void)HAL_ADC_Stop(&hadc3);
    return 0U;
  }
  {
    uint16_t value = (uint16_t)HAL_ADC_GetValue(&hadc3);

    (void)HAL_ADC_Stop(&hadc3);
    return value;
  }
}

void Battery_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_ADC3_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  /* PF10 ------> ADC3_IN8 */
  gpio.Pin = GPIO_PIN_10;
  gpio.Mode = GPIO_MODE_ANALOG;
  gpio.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &gpio);

  /* ADC clock = PCLK2 / 4 = 21 MHz (36 MHz max), set explicitly. */
  ADC123_COMMON->CCR = (ADC123_COMMON->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;

  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.ScanConvMode = DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.NbrOfConversion = 1U;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    return;
  }

  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 1U;
  sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
  (void)HAL_ADC_ConfigChannel(&hadc3, &sConfig);

  Battery_Update();
}

void Battery_Update(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t sum = 0U;
  uint32_t i;

  if ((uint32_t)(now - last_poll_tick) < BATTERY_ADC_POLLS_MS)
  {
    return;
  }
  last_poll_tick = now;

  for (i = 0U; i < BATTERY_ADC_SAMPLES; i++)
  {
    sum += (uint32_t)battery_adc_read_raw();
  }
  {
    float raw = (float)sum / (float)BATTERY_ADC_SAMPLES;

    /* 12-bit ADC, 3.3 V reference, resistive divider on the board. */
    battery_mv = (uint16_t)(raw * 3300.0f / 4096.0f * BOARD_VBAT_DIVIDER);
  }
}

uint16_t Battery_GetMillivolt(void)
{
  return battery_mv;
}
