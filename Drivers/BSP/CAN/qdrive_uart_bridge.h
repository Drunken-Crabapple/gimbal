#ifndef __QDRIVE_UART_BRIDGE_H
#define __QDRIVE_UART_BRIDGE_H

#include <stdint.h>

#define QDRIVE_UART_FRAME_LEN 5U

typedef struct
{
    uint8_t motor_id;
    uint8_t cmd;
    int16_t data;
} qdrive_uart_command_t;

typedef struct
{
    uint8_t frame[QDRIVE_UART_FRAME_LEN];
    uint8_t index;
} qdrive_uart_rx_state_t;

static inline uint8_t qdrive_uart_crc8(const uint8_t *data, uint32_t len)
{
    uint8_t crc = 0x00U;
    uint32_t i;

    if (data == 0 || len == 0U)
    {
        return 0U;
    }

    while (len--)
    {
        crc ^= *data++;
        for (i = 0U; i < 8U; i++)
        {
            if (crc & 0x80U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }

    return crc;
}

static inline uint8_t qdrive_uart_is_cmd(uint8_t cmd)
{
    switch (cmd)
    {
        case 0x00U:
        case 0x01U:
        case 0x02U:
        case 0x03U:
        case 0x04U:
        case 0x05U:
        case 0x06U:
        case 0x07U:
        case 0x08U:
        case 0xFBU:
        case 0xFEU:
        case 0xFFU:
            return 1U;
        default:
            return 0U;
    }
}

/*
    校验合法性
*/
static inline uint8_t qdrive_uart_parse_frame(const uint8_t frame[QDRIVE_UART_FRAME_LEN],
                                              qdrive_uart_command_t *out)
{
    uint16_t raw_data;

    if (frame == 0 || out == 0)
    {
        return 0U;
    }

    if (frame[0] > 0x0FU)
    {
        return 0U;
    }

    if (!qdrive_uart_is_cmd(frame[1]))
    {
        return 0U;
    }

    if (qdrive_uart_crc8(frame, QDRIVE_UART_FRAME_LEN - 1U) != frame[4])
    {
        return 0U;
    }

    raw_data = (uint16_t)frame[2] | ((uint16_t)frame[3] << 8);
    out->motor_id = frame[0];
    out->cmd = frame[1];
    out->data = (int16_t)raw_data;

    return 1U;
}

static inline void qdrive_uart_rx_state_init(qdrive_uart_rx_state_t *state)
{
    uint8_t i;

    if (state == 0)
    {
        return;
    }

    for (i = 0U; i < QDRIVE_UART_FRAME_LEN; i++)
    {
        state->frame[i] = 0U;
    }
    state->index = 0U;
}

static inline uint8_t qdrive_uart_rx_push_byte(qdrive_uart_rx_state_t *state,
                                               uint8_t byte,
                                               qdrive_uart_command_t *out)
{
    if (state == 0 || out == 0)
    {
        return 0U;
    }

    state->frame[state->index++] = byte;

    if (state->index < QDRIVE_UART_FRAME_LEN)
    {
        return 0U;
    }

    state->index = 0U;
    return qdrive_uart_parse_frame(state->frame, out);
}

#endif
