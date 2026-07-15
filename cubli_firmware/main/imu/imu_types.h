#pragma once

// Generic 3-axis float vector.
// Shared by calibration, unit conversion, and orientation code so
// every stage of the pipeline (raw counts -> calibrated counts ->
// physical units -> orientation) passes the same vector type around.
typedef struct
{
    float x;
    float y;
    float z;
} vec3f_t;
