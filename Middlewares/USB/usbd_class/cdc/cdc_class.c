/**
 **************************************************************************
 * @file     cdc_class.c
 * @brief    usb cdc class type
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
#include <string.h>
#include "usbd_core.h"
#include "cdc_class.h"
#include "cdc_desc.h"

/** @addtogroup AT32F415_middlewares_usbd_class
 * @{
 */

/** @defgroup USB_cdc_class
 * @brief usb device class cdc demo
 * @{
 */


/* cdc data struct */
static cdc_struct_type cdc_struct;

/**
 * @brief  Read data from rx buffer
 *
 * @param  udev: to the structure of usbd_core_type
 * @param  data: receive buffer
 * @retval receive data len
 */
uint32_t usb_vcp_read(void *udev, uint8_t* data)
{
    uint16_t tmp_len = 0;
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    tmp_len = pcdc->rxlen;

    if (tmp_len == 0) {
        return 0;
    }

    memcpy(data, pcdc->rx_buff, tmp_len);
    /* start receiving next packet */
    usbd_ept_recv(pudev, USBD_CDC_BULK_OUT_EPT, pcdc->rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);

    pcdc->rxlen = 0;

    return tmp_len;
}

/**
 * @brief  Send data
 * @param  udev: to the structure of usbd_core_type
 * @param  data: send data buffer
 * @param  len: send length
 *
 * @retval number of bytes sent
 */
uint32_t usb_vcp_write(void *udev, const uint8_t* data, uint32_t len)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    if (pcdc->txlen) {
        /* previous packet not transmitted yet */
        return 0;
    }

    pcdc->txlen = len;
    usbd_ept_send(pudev, USBD_CDC_BULK_IN_EPT, (uint8_t*)data, len);

    return len;
}

/**
 * @brief
 * @param udev
 * @return
 */
uint32_t usb_vcp_available(void *udev)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    return pcdc->rxlen;
}

/**
 * @brief
 * @param cb
 */
void usb_vcp_rx_callback_set(void *udev, void (*cb)(uint8_t*, uint16_t))
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    pcdc->rx_cb = cb;
}

/**
 * @brief  usb device function
 * @param  udev: to the structure of usbd_core_type
 * @param  cmd: request number
 * @param  buff: request buffer
 * @param  len: buffer length
 * @retval none
 */
static void cdc_class_messages(void *udev, uint8_t cmd, uint8_t *buff, uint16_t len)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;
    (void)len;
    (void)pcdc;
    (void)buff;

    switch (cmd)
    {
        case SET_LINE_CODING:
            break;

        case GET_LINE_CODING:
            break;

        default:
            break;
    }
}

/**
 * @brief  initialize usb custom hid endpoint
 * @param  udev: to the structure of usbd_core_type
 * @retval status of usb_sts_type
 */
static usb_sts_type class_init_handler(void *udev)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    /* init cdc struct */
    pcdc->txlen= 0;
    pcdc->rxlen= 0;
    pcdc->rx_cb = NULL;

    /* open in endpoint */
    usbd_ept_open(pudev, USBD_CDC_INT_EPT, EPT_INT_TYPE, USBD_CDC_CMD_MAXPACKET_SIZE);

    /* open in endpoint */
    usbd_ept_open(pudev, USBD_CDC_BULK_IN_EPT, EPT_BULK_TYPE, USBD_CDC_IN_MAXPACKET_SIZE);

    /* open out endpoint */
    usbd_ept_open(pudev, USBD_CDC_BULK_OUT_EPT, EPT_BULK_TYPE, USBD_CDC_OUT_MAXPACKET_SIZE);

    /* set out endpoint to receive status */
    usbd_ept_recv(pudev, USBD_CDC_BULK_OUT_EPT, pcdc->rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);

    return USB_OK;
}

/**
 * @brief  clear endpoint or other state
 * @param  udev: to the structure of usbd_core_type
 * @retval status of usb_sts_type
 */
static usb_sts_type class_clear_handler(void *udev)
{
    usb_sts_type status = USB_OK;
    usbd_core_type *pudev = (usbd_core_type *)udev;

    /* close in endpoint */
    usbd_ept_close(pudev, USBD_CDC_INT_EPT);

    /* close in endpoint */
    usbd_ept_close(pudev, USBD_CDC_BULK_IN_EPT);

    /* close out endpoint */
    usbd_ept_close(pudev, USBD_CDC_BULK_OUT_EPT);

    return status;
}

/**
 * @brief  usb device class setup request handler
 * @param  udev: to the structure of usbd_core_type
 * @param  setup: setup packet
 * @retval status of usb_sts_type
 */
static usb_sts_type class_setup_handler(void *udev, usb_setup_type *setup)
{
    usb_sts_type status = USB_OK;
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    switch (setup->bmRequestType & USB_REQ_TYPE_RESERVED)
    {
    /* class request */
    case USB_REQ_TYPE_CLASS:
        if (setup->wLength)
        {
            if (setup->bmRequestType & USB_REQ_DIR_DTH)
            {
                cdc_class_messages(udev, setup->bRequest, pcdc->cmd, setup->wLength);
                usbd_ctrl_send(pudev, pcdc->cmd, setup->wLength);
            }
            else
            {
                pcdc->req = setup->bRequest;
                usbd_ctrl_recv(pudev, pcdc->cmd, setup->wLength);
            }
        }
        break;
    /* standard request */
    case USB_REQ_TYPE_STANDARD:
        switch (setup->bRequest)
        {
        case USB_STD_REQ_GET_DESCRIPTOR:
            usbd_ctrl_unsupport(pudev);
            break;
        case USB_STD_REQ_GET_INTERFACE:
        {
            static const uint8_t alt0 = 0;
            usbd_ctrl_send(pudev, (uint8_t *)&alt0, 1);
            break;
        }
        case USB_STD_REQ_SET_INTERFACE:
            if (setup->wValue != 0) {
                usbd_ctrl_unsupport(pudev);
            }
            break;
        case USB_STD_REQ_CLEAR_FEATURE:
            break;
        case USB_STD_REQ_SET_FEATURE:
            break;
        default:
            usbd_ctrl_unsupport(pudev);
            break;
        }
        break;
    default:
        usbd_ctrl_unsupport(pudev);
        break;
    }
    return status;
}

/**
 * @brief  usb device endpoint 0 in status stage complete
 * @param  udev: to the structure of usbd_core_type
 * @retval status of usb_sts_type
 */
static usb_sts_type class_ept0_tx_handler(void *udev)
{
    usb_sts_type status = USB_OK;
    (void)udev;

    /* ...user code... */

    return status;
}

/**
 * @brief  usb device endpoint 0 out status stage complete
 * @param  udev: usb device core handler type
 * @retval status of usb_sts_type
 */
static usb_sts_type class_ept0_rx_handler(void *udev)
{
    usb_sts_type status = USB_OK;
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;
    uint32_t recv_len = usbd_get_recv_len(pudev, 0);

    /* ...user code... */
    if (pcdc->req == SET_LINE_CODING)
    {
        /* class process */
        cdc_class_messages(udev, pcdc->req, pcdc->cmd, recv_len);
    }

    return status;
}

/**
 * @brief  usb device transmission complete handler
 * @param  udev: to the structure of usbd_core_type
 * @param  ept_num: endpoint number
 * @retval status of usb_sts_type
 */
static usb_sts_type class_in_handler(void *udev, uint8_t ept_num)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;
    usb_sts_type status = USB_OK;

    /* flush fifo, signal transmission complete */
    usbd_flush_tx_fifo(pudev, ept_num);
    pcdc->txlen = 0;

    return status;
}

/**
 * @brief  usb device endpoint receive data
 * @param  udev: to the structure of usbd_core_type
 * @param  ept_num: endpoint number
 * @retval status of usb_sts_type
 */
static usb_sts_type class_out_handler(void *udev, uint8_t ept_num)
{
    usb_sts_type status = USB_OK;
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    /* get endpoint receive data length  */
    pcdc->rxlen = usbd_get_recv_len(pudev, ept_num);
    /* Pass data to callback if set otherwise
     * usb_vcp_read must be called to prepare next receive
     */
    if(pcdc->rx_cb){
        pcdc->rx_cb( pcdc->rx_buff, pcdc->rxlen);
        /* prepare next receive */
        usbd_ept_recv(pudev, USBD_CDC_BULK_OUT_EPT, pcdc->rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);
    }
    return status;
}

/**
 * @brief  usb device sof handler
 * @param  udev: to the structure of usbd_core_type
 * @retval status of usb_sts_type
 */
static usb_sts_type class_sof_handler(void *udev)
{
    usb_sts_type status = USB_OK;
    (void)udev;

    /* ...user code... */

    return status;
}

/**
 * @brief  usb device event handler
 * @param  udev: to the structure of usbd_core_type
 * @param  event: usb device event
 * @retval status of usb_sts_type
 */
static usb_sts_type class_event_handler(void *udev, usbd_event_type event)
{
    usb_sts_type status = USB_OK;
    (void)udev;

    switch (event)
    {
    case USBD_RESET_EVENT:

        /* ...user code... */

        break;
    case USBD_SUSPEND_EVENT:

        /* ...user code... */

        break;
    case USBD_WAKEUP_EVENT:
        /* ...user code... */

        break;
    case USBD_INISOINCOM_EVENT:
        break;
    case USBD_OUTISOINCOM_EVENT:
        break;

    default:
        break;
    }
    return status;
}

/* usb device class handler */
usbd_class_handler_type cdc_class_handler = {
    class_init_handler,
    class_clear_handler,
    class_setup_handler,
    class_ept0_tx_handler,
    class_ept0_rx_handler,
    class_in_handler,
    class_out_handler,
    class_sof_handler,
    class_event_handler,
    &cdc_struct
};

/**
 * @}
 */

/**
 * @}
 */

/**
 * @}
 */