/**
  ******************************************************************************
  * @file    usb_device_conf.h
  * @brief   USB device stack general configuration (CubeMX-compatible layout).
  *
  * RoboMaster Development Board Type C, STM32F407IGH6, USB OTG FS device only.
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USB_DEVICE_CONF_H
#define __USB_DEVICE_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* --------------------------------------------- */
/* Maximum number of class interfaces. Only the CDC class is registered.      */
#define USBD_MAX_NUM_INTERFACES                         1U

/* ############################################# */
/* Identifiers passed to USBD_Init(): this firmware is a full-speed device.   */
#define DEVICE_FS                                   0U
#define DEVICE_HS                                   1U

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
/* Exported functions ------------------------------------------------------- */

#ifdef __cplusplus
}
#endif

#endif /* __USB_DEVICE_CONF_H */
