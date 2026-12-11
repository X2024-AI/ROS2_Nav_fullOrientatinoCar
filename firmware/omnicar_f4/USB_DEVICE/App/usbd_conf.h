/**
  ******************************************************************************
  * @file    usbd_conf.h
  * @brief   USB device configuration (CubeMX-compatible layout).
  *
  * The ST USB device library (usbd_def.h) includes this file and expects the
  * macros below. This firmware does not use the heap: the CDC class handle is
  * taken from a static pool (see USBD_StaticMalloc in usbd_conf.c).
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USBD_CONF_H
#define __USBD_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <string.h>
#include "usb_device_conf.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Common Config */
#define USBD_MAX_NUM_CONFIGURATION            1U
#define USBD_MAX_STR_DESC_SIZ                 0x100U
#define USBD_SELF_POWERED                     1U
#define USBD_DEBUG_LEVEL                      0U

/* Exported macro ------------------------------------------------------------*/
/* Memory management macros */
void  *USBD_StaticMalloc(uint32_t size);

#define USBD_malloc               USBD_StaticMalloc
#define USBD_free(x)              ((void)(x))
#define USBD_memset               memset
#define USBD_memcpy               memcpy
#define USBD_Delay                HAL_Delay

/* Exported functions ------------------------------------------------------- */

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CONF_H */
