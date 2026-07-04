#ifndef __QDRIVE_CAN_SCALE_H
#define __QDRIVE_CAN_SCALE_H

#include <stdint.h>

#define QDRIVE_PI      3.14159265358979323846f
#define QDRIVE_TWO_PI  (2.0f * QDRIVE_PI)

static inline int16_t qdrive_float_to_i16(float value, float full_scale)
{
    float raw = value * 32767.0f / full_scale;

    raw += raw >= 0.0f ? 0.5f : -0.5f;

    if (raw > 32767.0f)
    {
        raw = 32767.0f;
    }
    else if (raw < -32768.0f)
    {
        raw = -32768.0f;
    }

    return (int16_t)raw;
}

static inline int16_t qdrive_current_a_to_i16(float current_a)
{
    return qdrive_float_to_i16(current_a, 10.0f);
}

static inline int16_t qdrive_speed_rpm_to_i16(float speed_rpm)
{
    return qdrive_float_to_i16(speed_rpm, 1000.0f);
}

static inline int16_t qdrive_angle_rad_to_i16(float angle_rad)
{
    uint32_t raw;

    while (angle_rad < 0.0f)
    {
        angle_rad += QDRIVE_TWO_PI;
    }

    while (angle_rad >= QDRIVE_TWO_PI)
    {
        angle_rad -= QDRIVE_TWO_PI;
    }

    raw = (uint32_t)(angle_rad * 65535.0f / QDRIVE_TWO_PI + 0.5f);
    if (raw > 65535U)
    {
        raw = 65535U;
    }

    return (int16_t)((uint16_t)raw);
}

static inline int16_t qdrive_step_rad_to_i16(float step_rad)
{
    return qdrive_float_to_i16(step_rad, QDRIVE_TWO_PI);
}

#endif
