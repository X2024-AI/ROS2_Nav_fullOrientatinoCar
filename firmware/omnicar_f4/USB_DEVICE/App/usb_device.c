/**
  ******************************************************************************
  * @file    usb_device.c
  * @brief   This file implements the USB Device library (CubeMX-compatible layout).
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

/* USER CODE BEGIN PRIVATE_DEFINITIONS */
/* USER CODE END PRIVATE_DEFINITIONS */

/* Private variables ---------------------------------------------------------*/
USBD_HandleTypeDef hUsbDeviceFS;

/* Private function prototypes -----------------------------------------------*/
static void USB_Device_Error_Handler(void);

/* USER CODE BEGIN PRIVATE_FUNCTIONS_DECLARATION */
/* USER CODE END PRIVATE_FUNCTIONS_DECLARATION */

static void USB_Device_Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

/**
  * @brief  USB Device Initialization (CDC virtual COM port, full speed).
  * @retval None
  */
void MX_USB_Device_Init(void)
{
  /* USER CODE BEGIN USB_Device_Init_PreTreatment */
  /* USER CODE END USB_Device_Init_PreTreatment */

  /* Init Device Library, add supported class and start the library. */
  if (USBD_Init(&hUsbDeviceFS, &FS_Desc, DEVICE_FS) != USBD_OK)
  {
    USB_Device_Error_Handler();
  }

  if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK)
  {
    USB_Device_Error_Handler();
  }

  if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_Interface_fops_FS) != USBD_OK)
  {
    USB_Device_Error_Handler();
  }

  /* USER CODE BEGIN USB_Device_Init_PreTreatment_2 */
  /* USER CODE END USB_Device_Init_PreTreatment_2 */

  /* Start Device Process */
  if (USBD_Start(&hUsbDeviceFS) != USBD_OK)
  {
    USB_Device_Error_Handler();
  }

  /* USER CODE BEGIN USB_Device_Init_PostTreatment */
  /* USER CODE END USB_Device_Init_PostTreatment */
}
