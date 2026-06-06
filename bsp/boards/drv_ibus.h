/****************************************************************************
 *  Copyright (C) 2020 RoboMaster.
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <http://www.gnu.org/licenses/>.
 ***************************************************************************/

#ifndef __DRV_IBUS_H__
#define __DRV_IBUS_H__

#ifdef DRV_IBUS_H_GLOBAL
    #define DRV_IBUS_H_EXTERN
#else
    #define DRV_IBUS_H_EXTERN extern
#endif

#include <stdint.h>

#include "fifo.h"

typedef int32_t (*ibus_rx_callback_t)(uint8_t *buff, uint16_t len);

#define IBUS_RX_BUFFER_SIZE      (64u)
#define IBUS_DATA_LEN            (32u)
#define IBUS_FRAME_HEADER        (0x20u)
#define IBUS_FRAME_COMMAND       (0x40u)

DRV_IBUS_H_EXTERN volatile uint16_t ibus_debug_rx_len;
DRV_IBUS_H_EXTERN volatile uint8_t ibus_debug_frame_ok;
DRV_IBUS_H_EXTERN volatile uint16_t ibus_debug_checksum_calc;
DRV_IBUS_H_EXTERN volatile uint16_t ibus_debug_checksum_frame;
DRV_IBUS_H_EXTERN volatile uint16_t ibus_debug_channel[18];
DRV_IBUS_H_EXTERN volatile uint8_t ibus_debug_last_frame[IBUS_DATA_LEN];

void ibus_uart_init(ibus_rx_callback_t rx_fn,
                    ibus_rx_callback_t forword_fn);

uint32_t ibus_uart_rx_data_handle(UART_HandleTypeDef *huart);
uint16_t ibus_channel_parse(const uint8_t *buff, uint8_t ch);

#endif // __DRV_IBUS_H__
