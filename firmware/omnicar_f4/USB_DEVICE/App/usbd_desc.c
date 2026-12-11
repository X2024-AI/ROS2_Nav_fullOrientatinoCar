/**
  ******************************************************************************
  * @file    usbd_desc.c
  * @brief   This file provides the USBD descriptors and string formatting method
  *          (CubeMX-compatible layout). Based on ST's USB device examples
  *          (STM32CubeF4 V1.28.3, BSD-3-Clause).
  *
  * The serial string is fixed on purpose so that a udev rule on the NUC can
  * bind this board to /dev/omnicar (see udev/99-omnicar.rules).
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_conf.h"

/* USER CODE BEGIN PRIVATE_DEFINITIONS */
/* USER CODE END PRIVATE_DEFINITIONS */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define USBD_VID                      0x0483U
#define USBD_PID                      0x5740U
#define USBD_LANGID_STRING            1033U
#define USBD_MANUFACTURER_STRING      "OMNICAR"
#define USBD_PRODUCT_FS_STRING        "OMNICAR Base Controller"
#define USBD_CONFIGURATION_FS_STRING  "OMNICAR CDC Config"
#define USBD_INTERFACE_FS_STRING      "OMNICAR CDC Interface"
#define USBD_SERIAL_STRING            "OMNICAR-TYPEC-0001"

/* Private macro -------------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
uint8_t *USBD_FS_DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
uint8_t *USBD_FS_LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
uint8_t *USBD_FS_ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
uint8_t *USBD_FS_ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
uint8_t *USBD_FS_SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
uint8_t *USBD_FS_ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);
uint8_t *USBD_FS_InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length);

#ifdef USBD_SUPPORT_USER_STRING_DESC
uint8_t *USBD_FS_USRStringDesc(USBD_SpeedTypeDef speed, uint8_t idx, uint16_t *length);
#endif /* USBD_SUPPORT_USER_STRING_DESC */

/* Private variables ---------------------------------------------------------*/
USBD_DescriptorsTypeDef FS_Desc =
{
  USBD_FS_DeviceDescriptor
  , USBD_FS_LangIDStrDescriptor
  , USBD_FS_ManufacturerStrDescriptor
  , USBD_FS_ProductStrDescriptor
  , USBD_FS_SerialStrDescriptor
  , USBD_FS_ConfigStrDescriptor
  , USBD_FS_InterfaceStrDescriptor
};

#if defined ( __ICCARM__ ) /*!< IAR Compiler */
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN uint8_t USBD_FS_DeviceDesc[USB_LEN_DEV_DESC] __ALIGN_END =
{
  0x12,                       /* bLength */
  USB_DESC_TYPE_DEVICE,       /* bDescriptorType */
  0x00,                       /* bcdUSB */
  0x02,
  0x02,                       /* bDeviceClass */
  0x02,                       /* bDeviceSubClass */
  0x00,                       /* bDeviceProtocol */
  USB_MAX_EP0_SIZE,           /* bMaxPacketSize */
  LOBYTE(USBD_VID),           /* idVendor */
  HIBYTE(USBD_VID),           /* idVendor */
  LOBYTE(USBD_PID),           /* idProduct */
  HIBYTE(USBD_PID),           /* idProduct */
  0x00,                       /* bcdDevice rel. 2.00 */
  0x02,
  USBD_IDX_MFC_STR,           /* Index of manufacturer string */
  USBD_IDX_PRODUCT_STR,       /* Index of product string */
  USBD_IDX_SERIAL_STR,        /* Index of serial number string */
  USBD_MAX_NUM_CONFIGURATION  /* bNumConfigurations */
};

/* USB Standard Device Descriptor */
#if defined ( __ICCARM__ ) /*!< IAR Compiler */
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN uint8_t USBD_FS_LangIDStrDesc[USB_LEN_LANGID_STR_DESC] __ALIGN_END =
{
  USB_LEN_LANGID_STR_DESC,
  USB_DESC_TYPE_STRING,
  LOBYTE(USBD_LANGID_STRING),
  HIBYTE(USBD_LANGID_STRING)
};

#if defined ( __ICCARM__ ) /*!< IAR Compiler */
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN uint8_t USBD_FS_SerialStrDesc[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;

#if defined ( __ICCARM__ ) /*!< IAR Compiler */
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN uint8_t USBD_FS_StrDesc[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;

/* Private function prototypes -----------------------------------------------*/
static void USBD_FS_GetString(const uint8_t *desc, uint8_t *unicode, uint16_t *len);

/* Private functions ---------------------------------------------------------*/

/**
  * @brief  Return the device descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  *length = sizeof(USBD_FS_DeviceDesc);
  return USBD_FS_DeviceDesc;
}

/**
  * @brief  Return the LangID string descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  *length = sizeof(USBD_FS_LangIDStrDesc);
  return USBD_FS_LangIDStrDesc;
}

/**
  * @brief  Return the product string descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  if (speed == USBD_SPEED_HIGH)
  {
    USBD_FS_GetString((uint8_t *)USBD_PRODUCT_FS_STRING, USBD_FS_StrDesc, length);
  }
  else
  {
    USBD_FS_GetString((uint8_t *)USBD_PRODUCT_FS_STRING, USBD_FS_StrDesc, length);
  }
  return USBD_FS_StrDesc;
}

/**
  * @brief  Return the manufacturer string descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  USBD_FS_GetString((uint8_t *)USBD_MANUFACTURER_STRING, USBD_FS_StrDesc, length);
  return USBD_FS_StrDesc;
}

/**
  * @brief  Return the serial number string descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  UNUSED(speed);
  USBD_FS_GetString((uint8_t *)USBD_SERIAL_STRING, USBD_FS_SerialStrDesc, length);
  return USBD_FS_SerialStrDesc;
}

/**
  * @brief  Return the configuration string descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  if (speed == USBD_SPEED_HIGH)
  {
    USBD_FS_GetString((uint8_t *)USBD_CONFIGURATION_FS_STRING, USBD_FS_StrDesc, length);
  }
  else
  {
    USBD_FS_GetString((uint8_t *)USBD_CONFIGURATION_FS_STRING, USBD_FS_StrDesc, length);
  }
  return USBD_FS_StrDesc;
}

/**
  * @brief  Return the interface string descriptor
  * @param  speed : Current device speed
  * @param  length : Pointer to data length variable
  * @retval Pointer to descriptor buffer
  */
uint8_t *USBD_FS_InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  if (speed == USBD_SPEED_HIGH)
  {
    USBD_FS_GetString((uint8_t *)USBD_INTERFACE_FS_STRING, USBD_FS_StrDesc, length);
  }
  else
  {
    USBD_FS_GetString((uint8_t *)USBD_INTERFACE_FS_STRING, USBD_FS_StrDesc, length);
  }
  return USBD_FS_StrDesc;
}

/**
  * @brief  Create the string descriptor
  * @param  desc : descriptor string
  * @param  unicode : target string descriptor
  * @param  len : descriptor length
  * @retval None
  */
static void USBD_FS_GetString(const uint8_t *desc, uint8_t *unicode, uint16_t *len)
{
  uint8_t idx = 0U;
  uint8_t *pbuf;

  if (desc == NULL)
  {
    *len = 0U;
    return;
  }

  pbuf = &unicode[2];
  *pbuf++ = (uint8_t)desc[idx++];
  *pbuf++ = 0x00U;   /* UTF-16: high byte */

  while (desc[idx] != (uint8_t)'\0')
  {
    *pbuf++ = desc[idx++];
    *pbuf++ = 0x00U; /* UTF-16: high byte */
  }

  unicode[0] = (uint8_t)((uint16_t)((uint32_t)idx * 2U) + 2U);
  unicode[1] = USB_DESC_TYPE_STRING;
  *len = (uint16_t)unicode[0];
}
