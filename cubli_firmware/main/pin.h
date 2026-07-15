// Pin definitions
#pragma once

#include "driver/i2c.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

// ***************** ICM20948 IMU *****************
// SPI2 bus (MOSI=11, MISO=13, SCLK=12)
#define SPI_MOSI_GPIO               11          
#define SPI_MISO_GPIO               13          
#define SPI_SCLK_GPIO               12          
#define IMU_CS_GPIO                 10
#define IMU_INT_GPIO                14          // Active-low interrupt
#define IMU_SPI_CLOCK_HZ            3000000     // ICM20948 max SPI clock


// ****************** Reaction wheel motors ************************
// One per axis (X, Y, Z) 

// Motor X
#define MOTOR_X_PWM_PIN             4
#define MOTOR_X_DIR_PIN             5
#define MOTOR_X_START_PIN           6
#define MOTOR_X_ENC_A_PIN           7
#define MOTOR_X_ENC_B_PIN           15

// Motor Y
#define MOTOR_Y_PWM_PIN             35
#define MOTOR_Y_DIR_PIN             36
#define MOTOR_Y_START_PIN           37
#define MOTOR_Y_ENC_A_PIN           38
#define MOTOR_Y_ENC_B_PIN           39

// Motor Z
#define MOTOR_Z_PWM_PIN             19
#define MOTOR_Z_DIR_PIN             20
#define MOTOR_Z_START_PIN           21
#define MOTOR_Z_ENC_A_PIN           47
#define MOTOR_Z_ENC_B_PIN           48