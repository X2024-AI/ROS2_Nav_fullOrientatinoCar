/**
  ******************************************************************************
  * @file    usb_device.h
  * @brief   Header for usb_device.c (CubeMX-compatible layout).
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USB_DEVICE_H
#define __USB_DEVICE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbd_def.h"

/* USER CODE BEGIN INCLUDE */
/* USER CODE END INCLUDE */

/** @addtogroup USBD_OTG_DRIVER
  * @{
  */

/** @defgroup USBD_DRIVER USBD_DRIVER
  * @brief Usb device driver module
  * @{
  */

/** @defgroup USBD_DRIVER_Exported_Defines USBD_DRIVER_Exported_Defines
  * @brief Defines exported by USB Device driver
  * @{
  */
#define USBD_MAX_NUM_CLASSES 1U
/**
  * @}
  */

/** @defgroup USBD_DRIVER_Exported_Types USBD_DRIVER_Exported_Types
  * @brief Types exported by USB Device driver
  * @{
  */

/**
  * @}
  */

/** @defgroup USBD_DRIVER_Exported_Macros USBD_DRIVER_Exported_Macros
  * @brief Macros exported by USB Device driver
  * @{
  */

/**
  * @}
  */

/** @defgroup USBD_DRIVER_Exported_Variables USBD_DRIVER_Exported_Variables
  * @brief Variables exported by USB Device driver
  * @{
  */
extern USBD_HandleTypeDef hUsbDeviceFS;
/**
  * @}
  */

/** @defgroup USBD_DRIVER_Exported_FunctionsPrototype USBD_DRIVER_Exported_FunctionsPrototype
  * @brief Functions exported by USB Device driver
  * @{
  */
void MX_USB_Device_Init(void);
/**
  * @}
  */

/**
  * @}
  */

/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* __USB_DEVICE_H */
