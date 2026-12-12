/**
  **************************************************************************
  * @file     cdc_class.h
  * @brief    usb cdc class file
  **************************************************************************
  *
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  *
  * The software Board Support Package (BSP) that is made available to
  * download from Artery official website is the copyrighted work of Artery.
  * Artery authorizes customers to use, copy, and distribute the BSP
  * software and its related documentation for the purpose of design and
  * development in conjunction with Artery microcontrollers. Use of the
  * software is governed by this copyright notice and the following disclaimer.
  *
  * THIS SOFTWARE IS PROVIDED ON "AS IS" BASIS WITHOUT WARRANTIES,
  * GUARANTEES OR REPRESENTATIONS OF ANY KIND. ARTERY EXPRESSLY DISCLAIMS,
  * TO THE FULLEST EXTENT PERMITTED BY LAW, ALL EXPRESS, IMPLIED OR
  * STATUTORY OR OTHER WARRANTIES, GUARANTEES OR REPRESENTATIONS,
  * INCLUDING BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY,
  * FITNESS FOR A PARTICULAR PURPOSE, OR NON-INFRINGEMENT.
  *
  **************************************************************************
  */

 /* define to prevent recursive inclusion -------------------------------------*/
#ifndef __CDC_CLASS_H
#define __CDC_CLASS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "usb_std.h"
#include "usbd_core.h"

/** @addtogroup AT32F415_middlewares_usbd_class
  * @{
  */

/** @addtogroup USB_cdc_class
  * @{
  */

/** @defgroup USB_cdc_class_definition
  * @{
  */

/**
  * @brief usb cdc use endpoint define
  */
#define USBD_CDC_INT_EPT                0x83
#define USBD_CDC_BULK_IN_EPT            0x81
#define USBD_CDC_BULK_OUT_EPT           0x01
#define USBD_CDC1_BULK_IN_EPT           0x82
#define USBD_CDC1_BULK_OUT_EPT          0x02

/**
  * @brief usb cdc in and out max packet size define
  */
#define USBD_CDC_IN_MAXPACKET_SIZE      0x40
#define USBD_CDC_OUT_MAXPACKET_SIZE     0x40
#define USBD_CDC_CMD_MAXPACKET_SIZE     0x08

/**
  * @}
  */

/** @defgroup USB_cdc_class_exported_types
  * @{
  */

/**
  * @brief usb cdc class struct
  */
typedef struct
{
    uint8_t req;
    uint16_t rxlen;
    uint16_t txlen;
    void(*rx_cb)(uint8_t*, uint16_t);
    uint8_t cmd[USBD_CDC_CMD_MAXPACKET_SIZE];
    uint8_t rx_buff[USBD_CDC_OUT_MAXPACKET_SIZE];
}cdc_struct_type;


/**
  * @}
  */

/** @defgroup USB_cdc_class_exported_functions
  * @{
  */
extern usbd_class_handler_type cdc_class_handler;

uint32_t usb_vcp_write(void *udev, const uint8_t* data, uint32_t len);
uint32_t usb_vcp_read(void *udev, uint8_t* data);
uint32_t usb_vcp_available(void *udev);
void usb_vcp_rx_callback_set(void *udev, void (*cb)(uint8_t*, uint16_t));
void usb_vcp_select(uint8_t port);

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

#endif




