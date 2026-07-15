#pragma once

#include <stdint.h>
#include "driver/spi_master.h"
#include "esp_err.h"

// ICM20948 register map (User Bank 0)
#define ICM20948_WHO_AM_I           0x00
#define ICM20948_USER_CTRL          0x03
#define ICM20948_PWR_MGMT_1         0x06
#define ICM20948_PWR_MGMT_2         0x07
#define ICM20948_INT_PIN_CFG        0x0F
#define ICM20948_INT_ENABLE_1       0x11
#define ICM20948_ACCEL_XOUT_H       0x2D
#define ICM20948_GYRO_XOUT_H        0x33
#define ICM20948_TEMP_OUT_H         0x39
#define ICM20948_REG_BANK_SEL       0x7F

// ICM20948 register map (User Bank 2)
#define ICM20948_GYRO_CONFIG_1      0x01    // Bank 2
#define ICM20948_ACCEL_CONFIG       0x14    // Bank 2

#define ICM20948_WHO_AM_I_VAL       0xEA
#define ICM20948_READ_FLAG          0x80

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} icm20948_vec3_t;

typedef struct {
    icm20948_vec3_t accel;
    icm20948_vec3_t gyro;
    int16_t         temp_raw;
} icm20948_raw_data_t;

esp_err_t icm20948_init(spi_device_handle_t *out_handle);
esp_err_t icm20948_read_raw(spi_device_handle_t handle, icm20948_raw_data_t *out);
float     icm20948_temp_celsius(int16_t temp_raw);
