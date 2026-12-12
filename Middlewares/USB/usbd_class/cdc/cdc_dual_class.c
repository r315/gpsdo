
#include <string.h>
#include "usbd_core.h"
#include "cdc_class.h"
#include "cdc_dual_desc.h"

static cdc_struct_type cdc_struct[2];
/* port targeted by the pending EP0 OUT data stage */
static uint8_t g_ctrl_port;
static uint8_t g_port_select;

/**
 * @brief
 * @param udev
 * @param data
 * @param len
 * @return
 */
uint32_t usb_vcp_write(void *udev, const uint8_t* data, uint32_t len)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)(pudev->class_handler->pdata) + g_port_select;
    uint8_t in_ep = g_port_select ? USBD_CDC1_BULK_IN_EPT : USBD_CDC_BULK_IN_EPT;

    if (pcdc->txlen) {
        /* previous packet not transmitted yet */
        return 0;
    }

    pcdc->txlen = len;
    usbd_ept_send(pudev, in_ep, (uint8_t*)data, len);

    return len;
}

/**
 * @brief
 * @param udev
 * @param data
 * @param len
 * @return
 */
uint32_t usb_vcp_read(void *udev, uint8_t* data)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)(pudev->class_handler->pdata) + g_port_select;
    uint8_t out_ep = g_port_select ? USBD_CDC1_BULK_OUT_EPT : USBD_CDC_BULK_OUT_EPT;

    uint8_t tmp_len = pcdc->rxlen;

    if (tmp_len == 0) {
        return 0;
    }

    memcpy(data, pcdc->rx_buff, tmp_len);
    /* start receiving next packet */
    usbd_ept_recv(pudev, out_ep, pcdc->rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);

    pcdc->rxlen = 0;

    return tmp_len;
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

    return pcdc[g_port_select].rxlen;
}

/**
 * @brief
 * @param cb
 */
void usb_vcp_rx_callback_set(void *udev, void (*cb)(uint8_t*, uint16_t))
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = (cdc_struct_type *)pudev->class_handler->pdata;

    pcdc[g_port_select].rx_cb = cb;
}

void usb_vcp_select(uint8_t port)
{
    if(port < 2){
        g_port_select = port;
    }
}
/**
  * @brief  Communication Interface Class Messages
  *
  * @param  pcdc: cdc_struct_type pointer
  * @param  req: request number
  * @param  buff: request buffer
  * @param  len: buffer length
  * @retval none
  */
static void cdc_class_messages(cdc_struct_type *pcdc, uint8_t req, uint8_t *buff, uint16_t len)
{
    static const uint8_t line_coding[] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 }; /* 115200 8N1 */
    (void)len;
    (void)pcdc;

    switch(req)
    {
        case GET_LINE_CODING:
            memcpy(buff, line_coding, sizeof(line_coding));
            break;

        /* discard line coding */
        case SET_LINE_CODING:
        case SET_CONTROL_LINE_STATE:
        default:
            break;
    }
}

/**
 * @brief
 * @param pudev
 * @param pcdc
 * @param setup
 */
static void cdc_class_request(usbd_core_type *pudev, cdc_struct_type *base, usb_setup_type *setup)
{
    uint8_t port = (setup->wIndex >> 1) & 1;
    cdc_struct_type *pcdc = &base[port];

    if (!setup->wLength) {
        /* SET_CONTROL_LINE_STATE: wValue bit0 = DTR, bit1 = RTS; store per port if you need it */
        return;
    }

    if (setup->bmRequestType & USB_REQ_DIR_DTH) {
        cdc_class_messages(pcdc, setup->bRequest, pcdc->cmd, setup->wLength);
        usbd_ctrl_send(pudev, pcdc->cmd, setup->wLength);
    } else {
        g_ctrl_port = port;
        pcdc->req = setup->bRequest;
        usbd_ctrl_recv(pudev, pcdc->cmd, setup->wLength);
    }
}

/**
 * @brief
 * @param pudev
 * @param pcdc
 * @param setup
 */
static void cdc_standard_request(usbd_core_type *pudev, cdc_struct_type *pcdc, usb_setup_type *setup)
{
    (void)pcdc;

    switch(setup->bRequest)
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
        case USB_STD_REQ_SET_CONFIGURATION:
            break;
        default:
            usbd_ctrl_unsupport(pudev);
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

    for(uint8_t i = 0; i < 2; i++){
        pcdc[i].txlen = 0;
        pcdc[i].rxlen = 0;
    }

    g_port_select = 0;

    usbd_ept_open(pudev, USBD_CDC_INT_EPT, EPT_INT_TYPE, USBD_CDC_CMD_MAXPACKET_SIZE);

    usbd_ept_open(pudev, USBD_CDC1_BULK_IN_EPT, EPT_BULK_TYPE, USBD_CDC_IN_MAXPACKET_SIZE);
    usbd_ept_open(pudev, USBD_CDC1_BULK_OUT_EPT, EPT_BULK_TYPE, USBD_CDC_OUT_MAXPACKET_SIZE);

    usbd_ept_open(pudev, USBD_CDC_BULK_IN_EPT, EPT_BULK_TYPE, USBD_CDC_IN_MAXPACKET_SIZE);
    usbd_ept_open(pudev, USBD_CDC_BULK_OUT_EPT, EPT_BULK_TYPE, USBD_CDC_OUT_MAXPACKET_SIZE);

    usbd_ept_recv(pudev, USBD_CDC1_BULK_OUT_EPT, pcdc[1].rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);
    usbd_ept_recv(pudev, USBD_CDC_BULK_OUT_EPT, pcdc[0].rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);

    return USB_OK;
}

/**
  * @brief  clear endpoint or other state
  * @param  udev: to the structure of usbd_core_type
  * @retval status of usb_sts_type
  */
static usb_sts_type class_clear_handler(void *udev)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;

    usbd_ept_close(pudev, USBD_CDC_INT_EPT);
    usbd_ept_close(pudev, USBD_CDC_BULK_IN_EPT);
    usbd_ept_close(pudev, USBD_CDC_BULK_OUT_EPT);
    usbd_ept_close(pudev, USBD_CDC1_BULK_IN_EPT);
    usbd_ept_close(pudev, USBD_CDC1_BULK_OUT_EPT);

    return USB_OK;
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

    switch(setup->bmRequestType & USB_REQ_TYPE_RESERVED)
    {
        /* class request */
        case USB_REQ_TYPE_CLASS:
            cdc_class_request(pudev, pcdc, setup);
            break;
        /* standard request */
        case USB_REQ_TYPE_STANDARD:
            cdc_standard_request(pudev, pcdc, setup);
            break;

        case USB_REQ_TYPE_VENDOR:
        case USB_REQ_TYPE_RESERVED:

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
    (void)udev;
    return USB_OK;
}

/**
  * @brief  usb device endpoint 0 out status stage complete
  * @param  udev: usb device core handler type
  * @retval status of usb_sts_type
  */
static usb_sts_type class_ept0_rx_handler(void *udev)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    cdc_struct_type *pcdc = &((cdc_struct_type *)pudev->class_handler->pdata)[g_ctrl_port];
    uint32_t recv_len = usbd_get_recv_len(pudev, 0);

    if(pcdc->req == SET_LINE_CODING){
        /* class process */
        cdc_class_messages(pcdc, pcdc->req, pcdc->cmd, recv_len);
    }

    return USB_OK;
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
    cdc_struct_type *pcdc;

    switch(ept_num){
        case USBD_CDC_BULK_IN_EPT & 0x7F:
            pcdc = (cdc_struct_type *)(pudev->class_handler->pdata);
            break;
        case USBD_CDC1_BULK_IN_EPT & 0x7F:
            pcdc = (cdc_struct_type *)(pudev->class_handler->pdata) + 1;
            break;
        default:
        /* notification endpoint: nothing to do */
        return USB_OK;
    }

    usbd_flush_tx_fifo(pudev, ept_num);
    pcdc->txlen = 0;

    return USB_OK;
}

/**
  * @brief  usb device endpoint receive data
  * @param  udev: to the structure of usbd_core_type
  * @param  ept_num: endpoint number
  * @retval status of usb_sts_type
  */
static usb_sts_type class_out_handler(void *udev, uint8_t ept_num)
{
    usbd_core_type *pudev = (usbd_core_type *)udev;
    uint8_t pcdc_idx = (USBD_CDC_BULK_OUT_EPT == ept_num) ? 0 : 1;
    cdc_struct_type *pcdc = (cdc_struct_type *)(pudev->class_handler->pdata) + pcdc_idx;

    pcdc->rxlen = usbd_get_recv_len(pudev, ept_num);

    /* Pass data to callback if set otherwise
     * usb_vcp_read must be called to prepare next receive
     */
    if(pcdc->rx_cb){
        pcdc->rx_cb( pcdc->rx_buff, pcdc->rxlen);
        /* prepare next receive */
        usbd_ept_recv(pudev, ept_num, pcdc->rx_buff, USBD_CDC_OUT_MAXPACKET_SIZE);
    }

    return USB_OK;
}

/**
  * @brief  usb device sof handler
  * @param  udev: to the structure of usbd_core_type
  * @retval status of usb_sts_type
  */
static usb_sts_type class_sof_handler(void *udev)
{
    (void)udev;
    return USB_OK;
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

    switch(event)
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
    cdc_struct
};