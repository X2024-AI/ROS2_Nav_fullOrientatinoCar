/**
  ******************************************************************************
  * @file    bmi088.c
  * @brief   BMI088 gyro driver over SPI1 (register level, no HAL SPI handle).
  *
  *          Register map and start-up sequence follow the Bosch BMI088 data
  *          sheet and DJI's "spi_bmi088" example for this board (RoboMaster
  *          Development-Board-C-Examples, 13.spi_bmi088).
  ******************************************************************************
  */

#include "bmi088.h"

/* ---------------- gyro register map (BMI088 gyro part) ---------------- */
#define BMI088_GYRO_CHIP_ID         0x00U
#define BMI088_GYRO_CHIP_ID_VALUE   0x0FU
#define BMI088_GYRO_RATE_X_LSB      0x02U   /* X_LSB 0x02, X_MSB 0x03, Y 0x04/0x05, Z 0x06/0x07 */
#define BMI088_GYRO_RANGE           0x0FU
#define BMI088_GYRO_RANGE_2000DPS   0x00U
#define BMI088_GYRO_BANDWIDTH       0x10U
#define BMI088_GYRO_ODR1000_BW116   0x82U   /* bit7 must be 1 */
#define BMI088_GYRO_LPM1            0x11U
#define BMI088_GYRO_NORMAL_MODE     0x00U
#define BMI088_GYRO_SOFTRESET       0x14U
#define BMI088_GYRO_SOFTRESET_VALUE 0xB6U

/* Board pins */
#define BMI088_CS_GYRO_PORT   GPIOB
#define BMI088_CS_GYRO_PIN    GPIO_PIN_0
#define BMI088_CS_ACCEL_PORT  GPIOA
#define BMI088_CS_ACCEL_PIN   GPIO_PIN_4

#define BMI088_CS_GYRO_LOW()   HAL_GPIO_WritePin(BMI088_CS_GYRO_PORT, BMI088_CS_GYRO_PIN, GPIO_PIN_RESET)
#define BMI088_CS_GYRO_HIGH()  HAL_GPIO_WritePin(BMI088_CS_GYRO_PORT, BMI088_CS_GYRO_PIN, GPIO_PIN_SET)
#define BMI088_CS_ACCEL_HIGH() HAL_GPIO_WritePin(BMI088_CS_ACCEL_PORT, BMI088_CS_ACCEL_PIN, GPIO_PIN_SET)

volatile uint32_t g_bmi088_spi_errors = 0U;

static uint8_t  imu_ok = 0U;
static int32_t  gyro_sum[3] = {0, 0, 0};
static uint32_t gyro_samples = 0U;
static int16_t  gyro_last[3] = {0, 0, 0};

/**
  * @brief  Full-duplex transfer on SPI1 (8-bit frames).
  * @note   tx may be NULL to send 0xFF. Bounded waits so a stuck bus can never
  *         hang the control interrupt.
  */
static uint8_t bmi088_spi_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
  uint32_t i;
  uint32_t timeout;

  for (i = 0U; i < n; i++)
  {
    timeout = 20000U;
    while ((SPI1->SR & SPI_SR_TXE) == 0U)
    {
      if (--timeout == 0U)
      {
        return 1U;
      }
    }
    *(volatile uint8_t *)&(SPI1->DR) = (tx != NULL) ? tx[i] : 0xFFU;

    timeout = 20000U;
    while ((SPI1->SR & SPI_SR_RXNE) == 0U)
    {
      if (--timeout == 0U)
      {
        return 1U;
      }
    }
    {
      uint8_t b = *(volatile uint8_t *)&(SPI1->DR);

      if (rx != NULL)
      {
        rx[i] = b;
      }
    }
  }

  timeout = 20000U;
  while ((SPI1->SR & SPI_SR_BSY) != 0U)
  {
    if (--timeout == 0U)
    {
      break;
    }
  }
  return 0U;
}

/* Gyro SPI protocol: bit7 of the first byte = read (1) / write (0), bit0 = 0
   for writes. A single dummy byte precedes the data on reads. */
static uint8_t bmi088_gyro_write(uint8_t reg, uint8_t value)
{
  uint8_t tx[2];
  uint8_t err;

  tx[0] = (uint8_t)(reg & 0x7EU);
  tx[1] = value;
  BMI088_CS_GYRO_LOW();
  err = bmi088_spi_xfer(tx, NULL, 2U);
  BMI088_CS_GYRO_HIGH();
  return err;
}

static uint8_t bmi088_gyro_read(uint8_t reg)
{
  uint8_t tx[2];
  uint8_t rx[2] = {0U, 0U};
  uint8_t err;

  tx[0] = (uint8_t)(reg | 0x80U);
  tx[1] = 0xFFU;
  BMI088_CS_GYRO_LOW();
  err = bmi088_spi_xfer(tx, rx, 2U);
  BMI088_CS_GYRO_HIGH();
  return (err != 0U) ? 0xFFU : rx[1];
}

/**
  * @brief  Configure GPIOs and SPI1 (master, mode 3, 5.25 MHz, software NSS).
  */
static void bmi088_hw_init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* PB3/PB4 are JTDO/NJTRST after reset. On STM32F4 there is no SWJ remap
     register: assigning the pins to SPI1 (AF5) below takes them over from the
     JTAG pins while SWD on PA13/PA14 keeps working (same as DJI's example). */

  __HAL_RCC_SPI1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Chip selects: idle high (accelerometer CS is left high, it is unused). */
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Pin = BMI088_CS_ACCEL_PIN;
  HAL_GPIO_Init(BMI088_CS_ACCEL_PORT, &gpio);
  gpio.Pin = BMI088_CS_GYRO_PIN;
  HAL_GPIO_Init(BMI088_CS_GYRO_PORT, &gpio);
  BMI088_CS_ACCEL_HIGH();
  BMI088_CS_GYRO_HIGH();

  /* PA7 = SPI1_MOSI, PB3 = SPI1_SCK, PB4 = SPI1_MISO */
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF5_SPI1;
  gpio.Pin = GPIO_PIN_7;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_3 | GPIO_PIN_4;
  HAL_GPIO_Init(GPIOB, &gpio);

  /* Master, software NSS (SSM=1, SSI=1), prescaler 16 (84 MHz / 16 = 5.25 MHz,
     sensor limit 10 MHz), CPOL=1 / CPHA=1 (mode 3), 8-bit, MSB first. */
  SPI1->CR1 = 0U;
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI |
              SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_CPOL | SPI_CR1_CPHA;
  SPI1->CR2 = 0U;
  SPI1->CR1 |= SPI_CR1_SPE;
}

uint8_t BMI088_Init(void)
{
  uint8_t id;

  imu_ok = 0U;
  bmi088_hw_init();

  /* The first SPI access switches the gyro from I2C to SPI mode. */
  (void)bmi088_gyro_read(BMI088_GYRO_CHIP_ID);
  HAL_Delay(1U);
  (void)bmi088_gyro_read(BMI088_GYRO_CHIP_ID);
  HAL_Delay(1U);

  /* Soft reset, then wait for the sensor to become ready. */
  (void)bmi088_gyro_write(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
  HAL_Delay(80U);

  (void)bmi088_gyro_read(BMI088_GYRO_CHIP_ID);
  HAL_Delay(1U);
  id = bmi088_gyro_read(BMI088_GYRO_CHIP_ID);
  HAL_Delay(1U);
  if (id != BMI088_GYRO_CHIP_ID_VALUE)
  {
    return 0U;
  }

  (void)bmi088_gyro_write(BMI088_GYRO_RANGE, BMI088_GYRO_RANGE_2000DPS);
  HAL_Delay(1U);
  (void)bmi088_gyro_write(BMI088_GYRO_BANDWIDTH, BMI088_GYRO_ODR1000_BW116);
  HAL_Delay(1U);
  (void)bmi088_gyro_write(BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE);
  HAL_Delay(1U);

  /* Read the configuration back to make sure it really landed. */
  if ((bmi088_gyro_read(BMI088_GYRO_RANGE) != BMI088_GYRO_RANGE_2000DPS) ||
      (bmi088_gyro_read(BMI088_GYRO_BANDWIDTH) != BMI088_GYRO_ODR1000_BW116))
  {
    return 0U;
  }

  /* Gyro start-up time from suspend mode (data sheet: typ. 30 ms). */
  HAL_Delay(30U);

  gyro_sum[0] = 0;
  gyro_sum[1] = 0;
  gyro_sum[2] = 0;
  gyro_samples = 0U;
  imu_ok = 1U;
  return 1U;
}

uint8_t BMI088_IsOk(void)
{
  return imu_ok;
}

void BMI088_Tick(void)
{
  uint8_t tx[8] = {0x80U, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
  uint8_t rx[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
  uint8_t err;

  if (imu_ok == 0U)
  {
    return;
  }

  /* Burst read from the chip-id register: rx[0] doubles as a transfer check. */
  BMI088_CS_GYRO_LOW();
  err = bmi088_spi_xfer(tx, rx, 8U);
  BMI088_CS_GYRO_HIGH();

  if ((err != 0U) || (rx[0] != BMI088_GYRO_CHIP_ID_VALUE))
  {
    g_bmi088_spi_errors++;
    return;                     /* keep the previous sample */
  }

  /* Registers 0x02..0x07 are X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB. */
  gyro_last[0] = (int16_t)((uint16_t)rx[2] | ((uint16_t)rx[3] << 8));
  gyro_last[1] = (int16_t)((uint16_t)rx[4] | ((uint16_t)rx[5] << 8));
  gyro_last[2] = (int16_t)((uint16_t)rx[6] | ((uint16_t)rx[7] << 8));

  gyro_sum[0] += gyro_last[0];
  gyro_sum[1] += gyro_last[1];
  gyro_sum[2] += gyro_last[2];
  gyro_samples++;
}

void BMI088_ReadGyro(int16_t gyro[3])
{
  if ((imu_ok == 0U) || (gyro_samples == 0U))
  {
    /* No fresh sample in this period (or no sensor): repeat the last value. */
    gyro[0] = gyro_last[0];
    gyro[1] = gyro_last[1];
    gyro[2] = gyro_last[2];
    return;
  }

  gyro[0] = (int16_t)(gyro_sum[0] / (int32_t)gyro_samples);
  gyro[1] = (int16_t)(gyro_sum[1] / (int32_t)gyro_samples);
  gyro[2] = (int16_t)(gyro_sum[2] / (int32_t)gyro_samples);

  gyro_sum[0] = 0;
  gyro_sum[1] = 0;
  gyro_sum[2] = 0;
  gyro_samples = 0U;
}
