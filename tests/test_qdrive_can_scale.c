#include <stdint.h>
#include <stdio.h>

#include "../Drivers/BSP/CAN/qdrive_can_scale.h"

int main(void)
{
    int failures = 0;

    if (qdrive_speed_rpm_to_i16(300.0f) != 0x2666)
    {
        printf("FAIL: 300rpm should encode to 0x2666\n");
        failures++;
    }

    if (qdrive_speed_rpm_to_i16(-300.0f) != (int16_t)0xD99A)
    {
        printf("FAIL: -300rpm should encode to 0xD99A\n");
        failures++;
    }

    if (qdrive_current_a_to_i16(10.5f) != 32767)
    {
        printf("FAIL: current positive limit should saturate\n");
        failures++;
    }

    if (failures)
    {
        return 1;
    }

    printf("all qdrive can scale tests passed\n");
    return 0;
}
