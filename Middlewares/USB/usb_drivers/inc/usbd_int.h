/**
 **************************************************************************
 * @file     usbd_int.h
 * @brief    usb interrupt header file
 **************************************************************************
 *
 * Copyright (c) 2025, Artery Technology, All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 *
 **************************************************************************
 */

/* define to prevent recursive inclusion -------------------------------------*/
#ifndef __USBD_INT_H
#define __USBD_INT_H

#ifdef __cplusplus
extern "C"
{
#endif

/** @addtogroup AT32F415_middlewares_usbd_drivers
 * @{
 */

/** @addtogroup USBD_drivers_int
 * @{
 */

/** @defgroup USBD_interrupt_exported_types
 * @{
 */
/* includes ------------------------------------------------------------------*/
#include "usb_core.h"

void usbd_irq_handler(otg_core_type *udev);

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
