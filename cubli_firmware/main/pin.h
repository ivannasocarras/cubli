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


// ****************** Battery voltage sense ************************
// 4S pack voltage through a 47k (top) / 10k (bottom) divider into
// GPIO1 = ADC1 channel 0. Full charge 16.8V -> ~2.95V at the pin,
// just inside the 12dB-attenuation ADC range. Must stay on ADC1
// (GPIO1-10): ADC2 doesn't work while WiFi is active.
#define VBAT_ADC_UNIT               ADC_UNIT_1
#define VBAT_ADC_CHANNEL            ADC_CHANNEL_0   // GPIO1
// Nominal (47k + 10k) / 10k = 5.7, corrected against a bench supply:
// firmware showed 17.7V at a true 16.7V, so 5.7 * 16.7/17.7 = 5.38.
// Re-derive the same way (ratio * true/displayed) if resistors change.
#define VBAT_DIVIDER_RATIO          5.38f


// ****************** Reaction wheel motors ************************
// One per axis (X, Y, Z) 

// Motor X 
#define MOTOR_X_PWM_PIN             4
#define MOTOR_X_DIR_PIN             5
#define MOTOR_X_START_PIN           6
#define MOTOR_X_ENC_A_PIN           7
#define MOTOR_X_ENC_B_PIN           15

// Motor Y 
// On the ESP32-S3-N16R8 GPIO 35/36/37 are considered octal-PSRAM these pins become contested 
// Best option: Purchase the ESP32-S3-DevKitC-1-N8R2 which features QUAD PSRAM for the PCB board
// Before purchasing use GPIO 16/17/18 for PWM/DIR/START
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