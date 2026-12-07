/**
 * @file    IO_Config_Override.h
 * @brief
 *
 * DAPLink Interface Firmware
 * Copyright (c) 2023, Arm Limited, All Rights Reserved
 * Copyright (c) 2023, mathias@brossard.org
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License"); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef __IO_CONFIG_H__
#define __IO_CONFIG_H__

#include "stm32f1xx.h"
#include "daplink.h"

COMPILER_ASSERT(DAPLINK_HIC_ID == DAPLINK_HIC_ID_STM32F103X8);

// nanoDAP V2.3 pin map. The board has no target power switch, so
// POWER_EN is not defined.

// USB control pin: low switches on the D+ pull-up
#define USB_CONNECT_PORT_ENABLE()    __HAL_RCC_GPIOB_CLK_ENABLE()
#define USB_CONNECT_PORT_DISABLE()   __HAL_RCC_GPIOB_CLK_DISABLE()
#define USB_CONNECT_PORT             GPIOB
#define USB_CONNECT_PIN              GPIO_PIN_15
#define USB_CONNECT_ON()             (USB_CONNECT_PORT->BRR  = USB_CONNECT_PIN)
#define USB_CONNECT_OFF()            (USB_CONNECT_PORT->BSRR = USB_CONNECT_PIN)

// nRESET OUT Pin
#define nRESET_PIN_PORT              GPIOB
#define nRESET_PIN                   GPIO_PIN_0
#define nRESET_PIN_Bit               0

// SWD; PB12 is tied to the SWDIO net and samples it
#define SWCLK_TCK_PIN_PORT           GPIOB
#define SWCLK_TCK_PIN                GPIO_PIN_13
#define SWCLK_TCK_PIN_Bit            13

#define SWDIO_OUT_PIN_PORT           GPIOB
#define SWDIO_OUT_PIN                GPIO_PIN_14
#define SWDIO_OUT_PIN_Bit            14

#define SWDIO_IN_PIN_PORT            GPIOB
#define SWDIO_IN_PIN                 GPIO_PIN_12
#define SWDIO_IN_PIN_Bit             12

// JTAG
#define JTAG_TCK_PIN_PORT            GPIOB
#define JTAG_TCK_PIN                 GPIO_PIN_13
#define JTAG_TCK_PIN_Bit             13

#define JTAG_TMS_PIN_PORT            GPIOB
#define JTAG_TMS_PIN                 GPIO_PIN_14
#define JTAG_TMS_PIN_Bit             14

#define JTAG_TDI_PIN_PORT            GPIOA
#define JTAG_TDI_PIN                 GPIO_PIN_7
#define JTAG_TDI_PIN_Bit             7

#define JTAG_TDO_PIN_PORT            GPIOA
#define JTAG_TDO_PIN                 GPIO_PIN_5
#define JTAG_TDO_PIN_Bit             5

// LEDs: a single active-low LED on PC13 serves every status
#define CONNECTED_LED_PORT           GPIOC
#define CONNECTED_LED_PIN            GPIO_PIN_13
#define CONNECTED_LED_PIN_Bit        13

#define RUNNING_LED_PORT             GPIOC
#define RUNNING_LED_PIN              GPIO_PIN_13
#define RUNNING_LED_Bit              13

#define PIN_HID_LED_PORT             GPIOC
#define PIN_HID_LED                  GPIO_PIN_13
#define PIN_HID_LED_Bit              13

#define PIN_CDC_LED_PORT             GPIOC
#define PIN_CDC_LED                  GPIO_PIN_13
#define PIN_CDC_LED_Bit              13

#define PIN_MSC_LED_PORT             GPIOC
#define PIN_MSC_LED                  GPIO_PIN_13
#define PIN_MSC_LED_Bit              13

#include "Driver_USART.h"
extern ARM_DRIVER_USART Driver_USART2;
#define CMSIS_UART_INSTANCE          (Driver_USART2)
#define CMSIS_UART_IRQ               (USART2_IRQn)

#endif
