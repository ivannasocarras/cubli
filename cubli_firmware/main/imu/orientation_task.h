#pragma once

#include "esp_err.h"
#include "driver/spi_master.h"

#include "imu_calibration.h"
#include "orientation/orientation_types.h"

#define ORIENTATION_TASK_STACK_SIZE    4096
#define ORIENTATION_TASK_PRIORITY      5
#define ORIENTATION_TASK_PERIOD_MS     5       // ~200 Hz

// ------- Orientation task -------
// Owns the read -> calibrate -> convert -> fuse (Madgwick) pipeline.
// Runs as its own FreeRTOS task; other tasks read the fused result
// through orientation_task_get_latest() rather than touching the IMU
// directly.
//
// Caller (main.c) is responsible for hardware bring-up: the SPI bus
// and icm20948_init() must already be done, and accel/gyro
// calibration must already be measured (or defaulted via
// imu_accel_calibration_set_default/imu_gyro_calibration_set_default)
// before calling this.
esp_err_t orientation_task_start(spi_device_handle_t imu,
                                  const imu_accel_calibration_t *accel_cal,
                                  const imu_gyro_calibration_t *gyro_cal);

// Full published state: fused orientation (quaternion + Euler radians)
// plus the calibrated, unit-converted angular velocity (rad/s) that fed
// the same filter update. All three come from the same loop iteration.
typedef struct
{
    quaternion_t   quaternion;
    euler_angles_t euler;
    vec3f_t        angular_velocity_rads;
} imu_telemetry_t;

// Thread-safe copy of the most recently fused telemetry.
void orientation_task_get_latest(imu_telemetry_t *out);

// True once the acquire window has elapsed and the filter runs at the low
// flight beta. Before that the quaternion is still converging from identity,
// so the fused angles sweep through values they never truly held - anything
// gating on "the cube is near X" must wait for this.
bool orientation_task_is_acquired(void);
