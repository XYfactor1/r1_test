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

#include "usart.h"
#include "drv_ibus.h"

extern UART_HandleTypeDef huart3;

static int ibus_uart_receive_dma_no_it(UART_HandleTypeDef *huart, uint8_t *pData, uint32_t size);
static uint8_t ibus_frame_check(const uint8_t *buff, uint16_t len, uint16_t *checksum_calc, uint16_t *checksum_frame);

ibus_rx_callback_t ibus_rx_callback = NULL;
ibus_rx_callback_t ibus_forword_callback = NULL;

static uint8_t ibus_uart_rx_buff[IBUS_RX_BUFFER_SIZE];

volatile uint16_t ibus_debug_rx_len;
volatile uint8_t ibus_debug_frame_ok;
volatile uint16_t ibus_debug_checksum_calc;
volatile uint16_t ibus_debug_checksum_frame;
volatile uint16_t ibus_debug_channel[18];
volatile uint8_t ibus_debug_last_frame[IBUS_DATA_LEN];

void ibus_uart_init(ibus_rx_callback_t rx_fn,
                    ibus_rx_callback_t forword_fn)
{
    ibus_uart_receive_dma_no_it(&huart3, ibus_uart_rx_buff, IBUS_RX_BUFFER_SIZE);

    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
    ibus_rx_callback = rx_fn;
    ibus_forword_callback = forword_fn;
}

/**
  * @brief  uart idle interupt
  * @param
  * @retval error code
  */
uint32_t ibus_uart_rx_data_handle(UART_HandleTypeDef *huart)
{
    uint16_t rx_len;
    uint8_t frame_ok;

    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
    {
        /* clear idle it flag avoid idle interrupt all the time */
        __HAL_UART_CLEAR_IDLEFLAG(huart);

        /* clear DMA transfer complete flag */
        __HAL_DMA_DISABLE(huart->hdmarx);

        rx_len = IBUS_RX_BUFFER_SIZE - huart->hdmarx->Instance->NDTR;
        ibus_debug_rx_len = rx_len;

        for (uint16_t i = 0; i < IBUS_DATA_LEN; i++)
        {
            ibus_debug_last_frame[i] = ibus_uart_rx_buff[i];
        }

        frame_ok = ibus_frame_check(ibus_uart_rx_buff, rx_len,
                                    (uint16_t *)&ibus_debug_checksum_calc,
                                    (uint16_t *)&ibus_debug_checksum_frame);
        ibus_debug_frame_ok = frame_ok;

        if (frame_ok)
        {
            for (uint8_t i = 0; i < 18u; i++)
            {
                ibus_debug_channel[i] = ibus_channel_parse(ibus_uart_rx_buff, i + 1u);
            }

            if (ibus_rx_callback != NULL)
            {
                ibus_rx_callback(ibus_uart_rx_buff, IBUS_DATA_LEN);
            }

            if (ibus_forword_callback != NULL)
            {
                ibus_forword_callback(ibus_uart_rx_buff, IBUS_DATA_LEN);
            }
        }

        /* restart dma transmission */
        __HAL_DMA_SET_COUNTER(huart->hdmarx, IBUS_RX_BUFFER_SIZE);
        __HAL_DMA_ENABLE(huart->hdmarx);
    }
    return 0;
}

/**
  * @brief  ibus frame verification
  * @param
  * @retval frame valid flag
  */
static uint8_t ibus_frame_check(const uint8_t *buff, uint16_t len, uint16_t *checksum_calc, uint16_t *checksum_frame)
{
    uint16_t checksum = 0xFFFFu;
    uint16_t frame_checksum;

    if ((buff == NULL) || (len != IBUS_DATA_LEN))
    {
        return 0;
    }

    if ((buff[0] != IBUS_FRAME_HEADER) || (buff[1] != IBUS_FRAME_COMMAND))
    {
        return 0;
    }

    for (uint16_t i = 0; i < (IBUS_DATA_LEN - 2u); i++)
    {
        checksum -= buff[i];
    }

    frame_checksum = (uint16_t)buff[IBUS_DATA_LEN - 2u] |
                     ((uint16_t)buff[IBUS_DATA_LEN - 1u] << 8);

    if (checksum_calc != NULL)
    {
        *checksum_calc = checksum;
    }

    if (checksum_frame != NULL)
    {
        *checksum_frame = frame_checksum;
    }

    return (checksum == frame_checksum);
}

uint16_t ibus_channel_parse(const uint8_t *buff, uint8_t ch)
{
    if ((buff == NULL) || (ch < 1u) || (ch > 18u))
    {
        return 0;
    }

    if (ch <= 12u)
    {
        uint8_t low_idx = 2u + (uint8_t)((ch - 1u) * 2u);
        uint8_t mix_idx = 3u + (uint8_t)((ch - 1u) * 2u);

        return (uint16_t)buff[low_idx] | (((uint16_t)buff[mix_idx] & 0xF0u) << 4);
    }

    if (ch == 13u)
    {
        return (uint16_t)buff[26] | ((((uint16_t)buff[27]) & 0x0Fu) << 8);
    }

    if (ch == 14u)
    {
        return (uint16_t)buff[28] | ((((uint16_t)buff[29]) & 0x0Fu) << 8);
    }

    if (ch == 15u)
    {
        return ((uint16_t)buff[3] & 0x0Fu) |
               ((((uint16_t)buff[5]) & 0x0Fu) << 4) |
               ((((uint16_t)buff[7]) & 0x0Fu) << 8);
    }

    if (ch == 16u)
    {
        return ((uint16_t)buff[9] & 0x0Fu) |
               ((((uint16_t)buff[11]) & 0x0Fu) << 4) |
               ((((uint16_t)buff[13]) & 0x0Fu) << 8);
    }

    if (ch == 17u)
    {
        return ((uint16_t)buff[15] & 0x0Fu) |
               ((((uint16_t)buff[17]) & 0x0Fu) << 4) |
               ((((uint16_t)buff[19]) & 0x0Fu) << 8);
    }

    return ((uint16_t)buff[21] & 0x0Fu) |
           ((((uint16_t)buff[23]) & 0x0Fu) << 4) |
           ((((uint16_t)buff[25]) & 0x0Fu) << 8);
}

/**
  * @brief  ibus uart dma configration
  * @param
  * @retval error code
  */
static int ibus_uart_receive_dma_no_it(UART_HandleTypeDef *huart, uint8_t *pData, uint32_t size)
{
    uint32_t tmp = 0;

    tmp = huart->RxState;
    if (tmp == HAL_UART_STATE_READY)
    {
        if ((pData == NULL) || (size == 0))
        {
            return HAL_ERROR;
        }

        /* Process Locked */
        __HAL_LOCK(huart);

        huart->pRxBuffPtr = pData;
        huart->RxXferSize = size;

        huart->ErrorCode = HAL_UART_ERROR_NONE;

        /* Enable the DMA Stream */
        HAL_DMA_Start(huart->hdmarx, (uint32_t)&huart->Instance->DR,
                      (uint32_t)pData, size);

        /* Enable the DMA transfer for the receiver request by setting the DMAR bit
        in the UART CR3 register */
        SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);

        /* Process Unlocked */
        __HAL_UNLOCK(huart);

        return HAL_OK;
    }
    else
    {
        return HAL_BUSY;
    }
}
