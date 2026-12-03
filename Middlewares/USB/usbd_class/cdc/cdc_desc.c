/**
  **************************************************************************
  * @file     cdc_desc.c
  * @brief    usb cdc device descriptor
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
#include "stdio.h"
#include "usb_std.h"
#include "usbd_sdr.h"
#include "usbd_core.h"
#include "cdc_desc.h"

/**
  * @brief usb device standard descriptor
  */
static uint8_t g_usbd_descriptor[USB_DEVICE_DESC_LEN] =
{
    USB_DEVICE_DESC_LEN,                   /* bLength */
    USB_DESCIPTOR_TYPE_DEVICE,             /* bDescriptorType */
    0x00, 0x02,                            /* bcdUSB */
    0x02,                                  /* bDeviceClass: 0x02 Communications and CDC Control */
    0x00,                                  /* bDeviceSubClass */
    0x00,                                  /* bDeviceProtocol */
    USB_MAX_EP0_SIZE,                      /* bMaxPacketSize */
    LBYTE(USBD_CDC_VENDOR_ID),             /* idVendor */
    HBYTE(USBD_CDC_VENDOR_ID),             /* idVendor */
    LBYTE(USBD_CDC_PRODUCT_ID),            /* idProduct */
    HBYTE(USBD_CDC_PRODUCT_ID),            /* idProduct */
    0x00,                                  /* bcdDevice rel. 2.00 */
    0x02,
    USB_MFC_STRING,                        /* Index of manufacturer string */
    USB_PRODUCT_STRING,                    /* Index of product string */
    USB_SERIAL_STRING,                     /* Index of serial number string */
    1                                      /* bNumConfigurations */
};

/**
  * @brief usb configuration standard descriptor
  */
static uint8_t g_usbd_configuration[USBD_CDC_CONFIG_DESC_SIZE] =
{
    USB_DEVICE_CFG_DESC_LEN,               /* bLength: configuration descriptor size */
    USB_DESCIPTOR_TYPE_CONFIGURATION,      /* bDescriptorType: configuration */
    LBYTE(USBD_CDC_CONFIG_DESC_SIZE),      /* wTotalLength: bytes returned */
    HBYTE(USBD_CDC_CONFIG_DESC_SIZE),      /* wTotalLength: bytes returned */
    0x02,                                  /* bNumInterfaces: 2 interface */
    0x01,                                  /* bConfigurationValue: configuration value */
    0x04,                                  /* iConfiguration: index of string descriptor describing
                                                the configuration */
    0xC0,                                  /* bmAttributes: self powered */
    0x32,                                  /* MaxPower 100 mA: this current is used for detecting vbus */

    USB_DEVICE_IF_DESC_LEN,                /* bLength: interface descriptor size */
    USB_DESCIPTOR_TYPE_INTERFACE,          /* bDescriptorType: interface descriptor type */
    0x00,                                  /* bInterfaceNumber: number of interface */
    0x00,                                  /* bAlternateSetting: alternate set */
    0x01,                                  /* bNumEndpoints: number of endpoints */
    USB_CLASS_CODE_CDC,                    /* bInterfaceClass: CDC class code */
    0x02,                                  /* bInterfaceSubClass: subclass code, Abstract Control Model*/
    0x01,                                  /* bInterfaceProtocol: protocol code, AT Command */
    0x05,                                  /* iInterface: index of string descriptor */

    0x05,                                  /* bFunctionLength: size of this descriptor in bytes */
    USBD_CDC_CS_INTERFACE,                 /* bDescriptorType: CDC interface descriptor type */
    USBD_CDC_SUBTYPE_HEADER,               /* bDescriptorSubtype: Header function Descriptor 0x00*/
    LBYTE(CDC_BCD_NUM),
    HBYTE(CDC_BCD_NUM),                    /* bcdCDC: USB class definitions for communications */

    0x05,                                  /* bFunctionLength: size of this descriptor in bytes */
    USBD_CDC_CS_INTERFACE,                 /* bDescriptorType: CDC interface descriptor type */
    USBD_CDC_SUBTYPE_CMF,                  /* bDescriptorSubtype: Call Management function descriptor subtype 0x01 */
    0x00,                                  /* bmCapabilities: 0x00*/
    0x01,                                  /* bDataInterface: interface number of data class interface optionally used for call management */

    0x04,                                  /* bFunctionLength: size of this descriptor in bytes */
    USBD_CDC_CS_INTERFACE,                 /* bDescriptorType: CDC interface descriptor type */
    USBD_CDC_SUBTYPE_ACM,                  /* bDescriptorSubtype: Abstract Control Management functional descriptor subtype 0x02 */
    0x02,                                  /* bmCapabilities: Support Set_Line_Coding and Get_Line_Coding 0x02 */

    0x05,                                  /* bFunctionLength: size of this descriptor in bytes */
    USBD_CDC_CS_INTERFACE,                 /* bDescriptorType: CDC interface descriptor type */
    USBD_CDC_SUBTYPE_UFD,                  /* bDescriptorSubtype: Union Function Descriptor subtype 0x06 */
    0x00,                                  /* bControlInterface: The interface number of the communications or data class interface 0x00 */
    0x01,                                  /* bSubordinateInterface0: interface number of first subordinate interface in the union */

    USB_DEVICE_EPT_LEN,                    /* bLength: size of endpoint descriptor in bytes */
    USB_DESCIPTOR_TYPE_ENDPOINT,           /* bDescriptorType: endpoint descriptor type */
    USBD_CDC_INT_EPT,                      /* bEndpointAddress: the address of endpoint on usb device described by this descriptor */
    USB_EPT_DESC_INTERRUPT,                /* bmAttributes: endpoint attributes */
    LBYTE(USBD_CDC_CMD_MAXPACKET_SIZE),
    HBYTE(USBD_CDC_CMD_MAXPACKET_SIZE),    /* wMaxPacketSize: maximum packe size this endpoint */
    CDC_HID_BINTERVAL_TIME,                /* bInterval: interval for polling endpoint for data transfers */


    USB_DEVICE_IF_DESC_LEN,                /* bLength: interface descriptor size */
    USB_DESCIPTOR_TYPE_INTERFACE,          /* bDescriptorType: interface descriptor type */
    0x01,                                  /* bInterfaceNumber: number of interface */
    0x00,                                  /* bAlternateSetting: alternate set */
    0x02,                                  /* bNumEndpoints: number of endpoints */
    USB_CLASS_CODE_CDCDATA,                /* bInterfaceClass: CDC-data class code */
    0x00,                                  /* bInterfaceSubClass: Data interface subclass code 0x00*/
    0x00,                                  /* bInterfaceProtocol: data class protocol code 0x00 */
    0x06,                                  /* iInterface: index of string descriptor */

    USB_DEVICE_EPT_LEN,                    /* bLength: size of endpoint descriptor in bytes */
    USB_DESCIPTOR_TYPE_ENDPOINT,           /* bDescriptorType: endpoint descriptor type */
    USBD_CDC_BULK_IN_EPT,                  /* bEndpointAddress: the address of endpoint on usb device described by this descriptor */
    USB_EPT_DESC_BULK,                     /* bmAttributes: endpoint attributes */
    LBYTE(USBD_CDC_IN_MAXPACKET_SIZE),
    HBYTE(USBD_CDC_IN_MAXPACKET_SIZE),     /* wMaxPacketSize: maximum packe size this endpoint */
    0x00,                                  /* bInterval: interval for polling endpoint for data transfers */

    USB_DEVICE_EPT_LEN,                    /* bLength: size of endpoint descriptor in bytes */
    USB_DESCIPTOR_TYPE_ENDPOINT,           /* bDescriptorType: endpoint descriptor type */
    USBD_CDC_BULK_OUT_EPT,                 /* bEndpointAddress: the address of endpoint on usb device described by this descriptor */
    USB_EPT_DESC_BULK,                     /* bmAttributes: endpoint attributes */
    LBYTE(USBD_CDC_OUT_MAXPACKET_SIZE),
    HBYTE(USBD_CDC_OUT_MAXPACKET_SIZE),    /* wMaxPacketSize: maximum packe size this endpoint */
    0x00,                                  /* bInterval: interval for polling endpoint for data transfers */
};

/**
  * @brief usb string lang id
  */
static uint8_t g_string_lang_id[USBD_CDC_SIZ_STRING_LANGID] =
{
    USBD_CDC_SIZ_STRING_LANGID,
    USB_DESCIPTOR_TYPE_STRING,
    0x09,
    0x04,
};

static const char *g_usbd_desc_strings [] = {
    "",
    "Artery",                        /* MFC */
    "AT32 Virtual Com Port",         /* Product */
    "",                              /* Serial */
    "Virtual ComPort Config",        /* Configuration */
    "Virtual ComPort Interface",     /* Interface */
    "Virtual ComPort Data Interface",
};

static uint8_t g_usbd_desc_buffer[256];
static usbd_desc_type g_usbd_desc;

/**
  * @brief  standard usb unicode convert
  * @param  string: source string
  * @param  unicode_buf: unicode buffer
  * @retval length
  */
static uint16_t usbd_unicode_convert(const uint8_t *string, uint8_t *unicode_buf)
{
    uint16_t str_len = 0, id_pos = 2;

    while(*string != '\0'){
        str_len ++;
        unicode_buf[id_pos ++] = *string ++;
        unicode_buf[id_pos ++] = 0x00;
    }

    str_len = str_len * 2 + 2;
    unicode_buf[0] = (uint8_t)str_len;
    unicode_buf[1] = USB_DESCIPTOR_TYPE_STRING;

    return str_len;
}

/**
  * @brief  usb int convert to unicode
  * @param  value: int value
  * @param  pbus: unicode buffer
  * @param  len: length
  * @retval none
  */
static void usbd_int_to_unicode (uint32_t value , uint8_t *pbuf , uint8_t len)
{
    uint8_t idx = 0;
    uint8_t digit;

    for( idx = 0 ; idx < len ; idx ++)
    {
        digit = ((value >> 28) < 0xA ) ? '0' : ('A' - 10);
        pbuf[ 2 * idx] = (value >> 28) + digit;
        value = value << 4;
        pbuf[2 * idx + 1] = 0;
    }
}

/**
  * @brief  get device descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_descriptor(void)
{
    return &(const usbd_desc_type){
        (uint16_t)USB_DEVICE_DESC_LEN,
        g_usbd_descriptor
    };
}

/**
  * @brief  get device qualifier
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_qualifier(void)
{
    return NULL;
}

/**
  * @brief  get config descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_configuration(void)
{
    return &(const usbd_desc_type){
        sizeof(g_usbd_configuration),
        g_usbd_configuration
    };
}

/**
  * @brief  get other speed descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_other_speed(void)
{
    return NULL;
}

/**
  * @brief  get lang id descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_lang_id(void)
{
    return &(const usbd_desc_type){
        USBD_CDC_SIZ_STRING_LANGID,
        g_string_lang_id
    };
}

/**
 * @brief Get string by index
 *
 * @param index
 * @return usbd_desc_type*
 */
static const usbd_desc_type *get_device_string(uint8_t index)
{
    if(index > (sizeof(g_usbd_desc_strings) / sizeof(*g_usbd_desc_strings))){
        return NULL;
    }

    g_usbd_desc.length = usbd_unicode_convert((const uint8_t *)g_usbd_desc_strings[index], g_usbd_desc_buffer);
    g_usbd_desc.descriptor = g_usbd_desc_buffer;
    return &g_usbd_desc;
}

/**
  * @brief  get manufacturer descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_manufacturer_string(void)
{
    return get_device_string(USB_MFC_STRING);
}

/**
  * @brief  get product descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_product_string(void)
{
    return get_device_string(USB_PRODUCT_STRING);
}

/**
  * @brief  get serial descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_serial_string(void)
{
    uint32_t *uid = (uint32_t*)MCU_ID1;

    uid[0] += uid[2];

    if (uid[0] != 0){
        usbd_int_to_unicode (uid[0], &g_usbd_desc_buffer[2] , 8);
        usbd_int_to_unicode (uid[1], &g_usbd_desc_buffer[18] ,4);
    }

    g_usbd_desc_buffer[0] = USBD_CDC_SIZ_STRING_SERIAL;
    g_usbd_desc_buffer[1] = USB_DESCIPTOR_TYPE_STRING;

    return &(const usbd_desc_type){
        USBD_CDC_SIZ_STRING_SERIAL,
        g_usbd_desc_buffer
    };
}

/**
  * @brief  get interface descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_interface_string(void)
{
    return get_device_string(USB_INTERFACE_STRING);
}

/**
  * @brief  get device config descriptor
  * @param  none
  * @retval usbd_desc
  */
static const usbd_desc_type *get_device_config_string(void)
{
    return get_device_string(USB_CONFIG_STRING);
}

/**
 * @brief device descriptor handler structure
 */
usbd_desc_handler_type cdc_desc_handler =
{
    get_device_descriptor,
    get_device_qualifier,
    get_device_configuration,
    get_device_other_speed,
    get_device_lang_id,
    get_device_manufacturer_string,
    get_device_product_string,
    get_device_serial_string,
    get_device_interface_string,
    get_device_config_string,
    get_device_string,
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
