/**
  ******************************************************************************
  * @file    usbd_cdc_if.h
  * @brief   Header for usbd_cdc_if.c (CubeMX-compatible layout).
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USBD_CDC_IF_H
#define __USBD_CDC_IF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN INCLUDE */
#include "usbd_cdc.h"
/* USER CODE END INCLUDE */

/** @addtogroup USBD_CDC_IF_Exported_Defines
  * @{
  */
/* Define size for the receive and transmit buffer over CDC */
/* APP_RX_DATA_SIZE must be >= 64: the stack always arms the OUT endpoint for
   one full-size (64 byte) FS packet, whatever the host actually sends. */
#define APP_RX_DATA_SIZE  64U
#define APP_TX_DATA_SIZE  64U
/**
  * @}
  */

/** @addtogroup USBD_CDC_IF_Exported_Types
  * @{
  */
typedef enum
{
  CDC_RECEIVE_COMPLETED = 0U,
} CDC_ReceiveStateTypeDef;

extern USBD_CDC_LineCodingTypeDef LineCoding;
extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;
/**
  * @}
  */
/** @defgroup USBD_CDC_IF_Exported_Macros USBD_CDC_IF_Exported_Macros
  * @brief Commonly used macros
  * @{
  */
#define CDC_ACQUIRED 0U
#define CDC_NOT_ACQUIRED 1U
#define CDC_OK 0U
#define CDC_FAIL 1U
#define CDC_BUSY 2U

/* CDCInterfaceCallback */
/**
  * @}
  */
/** @defgroup USBD_CDC_IF_Exported_Variables USBD_CDC_IF_Exported_Variables
  * @brief Public variables.
  * @{
  */
extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
extern uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];
/**
  * @}
  */

/** @defgroup USBD_CDC_IF_Exported_FunctionsPrototype USBD_CDC_IF_Exported_FunctionsPrototype
  * @brief Public functions declaration.
  * @{
  */
uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len);

/* USER CODE BEGIN EXPORTED_FUNCTIONS */
/* 1 while the previous IN transfer has not completed: the TX buffer must not
   be modified and the next frame has to be skipped. */
uint8_t CDC_IsTransmitBusy_FS(void);
/* USER CODE END EXPORTED_FUNCTIONS */
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_H */
