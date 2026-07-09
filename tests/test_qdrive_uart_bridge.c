#include <stdint.h>
#include <stdio.h>

#include "../Drivers/BSP/CAN/qdrive_uart_bridge.h"

static int failures;

static void expect_true(int condition, const char *message)
{
    if (!condition)
    {
        printf("FAIL: %s\n", message);
        failures++;
    }
}

static void test_parse_valid_frame(void)
{
    const uint8_t frame[QDRIVE_UART_FRAME_LEN] = {0x03, 0x04, 0xE8, 0x03, 0x73};
    qdrive_uart_command_t cmd = {0};

    expect_true(qdrive_uart_parse_frame(frame, &cmd) == 1, "valid frame parses");
    expect_true(cmd.motor_id == 0x03, "motor id decoded");
    expect_true(cmd.cmd == 0x04, "cmd decoded");
    expect_true(cmd.data == 1000, "little-endian data decoded");
}

static void test_byte_stream_emits_after_five_valid_bytes(void)
{
    const uint8_t frame[QDRIVE_UART_FRAME_LEN] = {0x03, 0x04, 0xE8, 0x03, 0x73};
    qdrive_uart_rx_state_t state;
    qdrive_uart_command_t cmd = {0};
    uint8_t i;

    qdrive_uart_rx_state_init(&state);

    for (i = 0; i < QDRIVE_UART_FRAME_LEN - 1U; i++)
    {
        expect_true(qdrive_uart_rx_push_byte(&state, frame[i], &cmd) == 0,
                    "partial frame does not emit command");
    }

    expect_true(qdrive_uart_rx_push_byte(&state, frame[4], &cmd) == 1,
                "complete valid frame emits command");
    expect_true(cmd.motor_id == 0x03, "stream motor id decoded");
    expect_true(cmd.cmd == 0x04, "stream cmd decoded");
    expect_true(cmd.data == 1000, "stream data decoded");
}

static void test_byte_stream_rejects_bad_crc_and_resets(void)
{
    const uint8_t bad_frame[QDRIVE_UART_FRAME_LEN] = {0x03, 0x04, 0xE8, 0x03, 0x72};
    const uint8_t good_frame[QDRIVE_UART_FRAME_LEN] = {0x00, 0x01, 0x00, 0x00, 0x6B};
    qdrive_uart_rx_state_t state;
    qdrive_uart_command_t cmd = {0};
    uint8_t i;

    qdrive_uart_rx_state_init(&state);

    for (i = 0; i < QDRIVE_UART_FRAME_LEN; i++)
    {
        expect_true(qdrive_uart_rx_push_byte(&state, bad_frame[i], &cmd) == 0,
                    "bad crc frame never emits command");
    }

    for (i = 0; i < QDRIVE_UART_FRAME_LEN - 1U; i++)
    {
        expect_true(qdrive_uart_rx_push_byte(&state, good_frame[i], &cmd) == 0,
                    "state accepts new frame after bad crc");
    }

    expect_true(qdrive_uart_rx_push_byte(&state, good_frame[4], &cmd) == 1,
                "good frame emits after bad crc reset");
    expect_true(cmd.motor_id == 0x00, "enable frame motor id decoded");
    expect_true(cmd.cmd == 0x01, "enable frame cmd decoded");
    expect_true(cmd.data == 0, "enable frame data decoded");
}

int main(void)
{
    test_parse_valid_frame();
    test_byte_stream_emits_after_five_valid_bytes();
    test_byte_stream_rejects_bad_crc_and_resets();

    if (failures)
    {
        printf("%d test(s) failed\n", failures);
        return 1;
    }

    printf("all qdrive uart bridge tests passed\n");
    return 0;
}
