#pragma once

#include "../imu_types.h"

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} euler_angles_t;

typedef struct
{
    float w;
    float x;
    float y;
    float z;
} quaternion_t;