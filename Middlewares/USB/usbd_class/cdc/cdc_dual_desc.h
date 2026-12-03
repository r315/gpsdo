#ifndef __CDC_CDC_DESC_H
#define __CDC_CDC_DESC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "usbd_core.h"

#if 1
#define USBD_CDC_VENDOR_ID               0x2E3C
#define USBD_CDC_PRODUCT_ID              0x5740
#else
#define USBD_CDC_VENDOR_ID               0x1915
#define USBD_CDC_PRODUCT_ID              0xC00A
#endif


#define USBD_CDC_BCD_NUM                 0x0110
#define USBD_BCD_NUM                     0x0100

#define USBD_CDC_SIZ_STRING_LANGID       4
#define USBD_CDC_SIZ_STRING_SERIAL       0x1A
#define USBD_CDC_SUBTYPE_HEADER_LEN      0x05
#define USBD_CDC_SUBTYPE_CFM_LEN         0x05
#define USBD_CDC_SUBTYPE_UFD_LEN         0x05
#define USBD_CDC_SUBTYPE_ACM_LEN         0x04

#define USBD_CDC1_ENABLE                 1  /*!< Enable VCP1 */
#define USBD_CDC2_ENABLE                 1  /*!< Enable VCP2 */
#define USBD_COM_ENABLE                  0  /*!< Experimental, requires different VID/PID */

#if USBD_CDC1_ENABLE && USBD_CDC2_ENABLE
#define USBD_CONFIG_IF_NUM              4
#define USBD_CDC_CFG_DESC_SIZE          134
#elif USBD_CDC1_ENABLE
#define USBD_CONFIG_IF_NUM              2
#define USBD_CDC_CFG_DESC_SIZE          75
#elif USBD_COM_ENABLE
#define USBD_CONFIG_IF_NUM              1
#define USBD_CDC_CFG_DESC_SIZE          39
#endif

extern usbd_desc_handler_type cdc_desc_handler;

#ifdef __cplusplus
}
#endif

#endif
