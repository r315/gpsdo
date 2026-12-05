#ifndef __USB_CONF_H
#define __USB_CONF_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stddef.h>
#include "usb_at32f4xx.h"

/**
 * @brief enable usb device mode
 */
#define USE_OTG_DEVICE_MODE

/**
 * @brief enable usb host mode
 */
// #define USE_OTG_HOST_MODE

/**
 * @brief usb sof output enable
 * */
// #define USB_SOF_OUTPUT_ENABLE

/**
 * @brief ignore vbus detection, only available in at32f415xx revision C.
 *        at32f415xx revision B: (not support)
 *        the vbus detection pin (pa9) can not be used for other functionality.
 *        vbus pin must kept at VBUS or VDD.
 *
 *        at32f415xx revision C: (support)
 *        ignore vbus detection, the internal vbus is always valid.
 *        the vbus pin (pa9) can be used for other functionality.
 */

#define USB_VBUS_IGNORE

/**
 * @brief usb low power wakeup handler enable
 * */

/* #define USB_LOW_POWER_WAKUP */

/**
 * @brief
 * */
#define USB_ID USB_OTG1_ID
#define OTG_WKUP_IRQ OTGFS1_WKUP_IRQn
#define OTG_WKUP_HANDLER OTGFS1_WKUP_IRQHandler
#define OTG_WKUP_EXINT_LINE EXINT_LINE_18

#ifndef USB_VBUS_IGNORE
#define OTG_PIN_GPIO GPIOA
#define OTG_PIN_VBUS GPIO_PINS_9
#endif

#define OTG_PIN_ID GPIO_PINS_10

#ifdef USB_SOF_OUTPUT_ENABLE
#define OTG_PIN_SOF_GPIO GPIOA
#define OTG_PIN_SOF GPIO_PINS_8
#endif

/**
 * @brief usb device mode config
 */
#ifdef USE_OTG_DEVICE_MODE
    /**
     * @brief usb device mode fifo
     */
    /* otg1 device fifo */
#define USBD_RX_SIZE 128
#define USBD_EP0_TX_SIZE 24
#define USBD_EP1_TX_SIZE 64
#define USBD_EP2_TX_SIZE 20
#define USBD_EP3_TX_SIZE 16

/**
 * @brief usb endpoint max num define
 */
#ifndef USB_EPT_MAX_NUM
#define USB_EPT_MAX_NUM 4
#endif
#endif

/**
 * @brief usb host mode config
 */
#ifdef USE_OTG_HOST_MODE
#ifndef USB_HOST_CHANNEL_NUM
#define USB_HOST_CHANNEL_NUM 8
#endif

/**
 * @brief usb host mode fifo
 */
/* otg1 host fifo */
#define USBH_RX_FIFO_SIZE 128
#define USBH_NP_TX_FIFO_SIZE 96
#define USBH_P_TX_FIFO_SIZE 96
#endif

#ifdef USE_OTG_DEVICE_MODE
#define OTG_FIFO_SIZE                    320 /*!< otg usb total fifo size */
#endif

#if defined (__GNUC__)
  #ifndef ALIGNED_HEAD
    #define ALIGNED_HEAD
  #endif
  #ifndef ALIGNED_TAIL
    #define ALIGNED_TAIL                 __attribute__ ((aligned (4)))
  #endif
#endif


typedef otg_global_type usb_reg_type;

#ifdef __cplusplus
}
#endif

#endif
