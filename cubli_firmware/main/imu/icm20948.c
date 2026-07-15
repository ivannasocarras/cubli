/*
Low-Level ICM20948 Driver:
Provides raw data needed for calibration
Sets up the driver, verifies chip, 
configures accel and gyro, reads raw accel/gyro/temp data
*/

#include "icm20948.h"
#include "pin.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ICM20948";

// Writes one value to IMU register
static void spi_write_reg(spi_device_handle_t handle, uint8_t reg, uint8_t val)
{
    spi_transaction_t t = {
        // send 2 bytes (register address and value to write)
        .length    = 16,
        .tx_buffer = (uint8_t[]){ reg & ~ICM20948_READ_FLAG, val },
    };
    spi_device_transmit(handle, &t);
}

// Reads one value from IMU registerr
static uint8_t spi_read_reg(spi_device_handle_t handle, uint8_t reg)
{
    uint8_t rx[2] = {0};
    spi_transaction_t t = {
        // send 2 bytes (read the register address and dummy byte)
        .length    = 16,
        .tx_buffer = (uint8_t[]){ reg | ICM20948_READ_FLAG, 0x00 },
        .rx_buffer = rx,
    };
    spi_device_transmit(handle, &t);

    // register value comes back during second byte
    return rx[1];
}

// Reads multiple bytes in a row
// Accel and gyro data stored in consecutive registers
static void spi_read_burst(spi_device_handle_t handle, uint8_t reg, uint8_t *buf, size_t len)
{
    uint8_t tx[len + 1];
    uint8_t rx[len + 1];
    tx[0] = reg | ICM20948_READ_FLAG;
    for (size_t i = 1; i <= len; i++) tx[i] = 0x00;

    spi_transaction_t t = {
        .length    = (len + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_transmit(handle, &t);
    for (size_t i = 0; i < len; i++) buf[i] = rx[i + 1];
}

// Use banks, select bank than move to new bank
static void select_user_bank(spi_device_handle_t handle, uint8_t bank)
{
    // Bank field is bits [5:4]
    spi_write_reg(handle, ICM20948_REG_BANK_SEL, (bank & 0x03) << 4);
}

// Initialize the IMU
esp_err_t icm20948_init(spi_device_handle_t *out_handle)
{
    // Add IMU as a device on the SPI2 bus
    // Use SPI clock speed, SPI mode 0 (idle state of clk signal ->low/data sampled on rising edge)
    // Allow one queued transaction at a time
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = IMU_SPI_CLOCK_HZ, // 3MHz
        .mode           = 0,            // CPOL=0, CPHA=0
        .spics_io_num   = IMU_CS_GPIO,
        .queue_size     = 1,
    };

    // Adds IMU as SPI device 
    esp_err_t ret = spi_bus_add_device(SPI2_HOST, &dev_cfg, out_handle);
    
    // Fail log
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add SPI device: %s", esp_err_to_name(ret));
        return ret;
    }

    spi_device_handle_t h = *out_handle;

    // Reset device
    // Bank 0 selected, write 0x80 to PWR_MGMT_1
    select_user_bank(h, 0);
    spi_write_reg(h, ICM20948_PWR_MGMT_1, 0x80);   // device reset
    vTaskDelay(pdMS_TO_TICKS(100));

    // Wake up, auto-select best clock source
    spi_write_reg(h, ICM20948_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));

    // Verify WHO_AM_I
    uint8_t who = spi_read_reg(h, ICM20948_WHO_AM_I);
    // If the value is wrong return error
    if (who != ICM20948_WHO_AM_I_VAL) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: got 0x%02X, expected 0x%02X", who, ICM20948_WHO_AM_I_VAL);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "ICM20948 found (WHO_AM_I=0x%02X)", who);

    // Enable accel + gyro (clear disable bits in PWR_MGMT_2)
    spi_write_reg(h, ICM20948_PWR_MGMT_2, 0x00);

    // Bank 2: configure gyro (±2000 dps, 1x averaging) and accel (±8g)
    select_user_bank(h, 2);
    spi_write_reg(h, ICM20948_GYRO_CONFIG_1, 0x06);    // GYRO_FS_SEL=11 (±2000 dps), FCHOICE=1
    spi_write_reg(h, ICM20948_ACCEL_CONFIG,  0x04);    // ACCEL_FS_SEL=10 (±8g), FCHOICE=1

    // Return to bank 0 for data reads
    select_user_bank(h, 0);

    return ESP_OK;
}

// Read accel/gyro values
esp_err_t icm20948_read_raw(spi_device_handle_t handle, icm20948_raw_data_t *out)
{
    // Burst read 12 bytes: accel XYZ (6) + gyro XYZ (6) are contiguous from ACCEL_XOUT_H
    uint8_t buf[12];
    spi_read_burst(handle, ICM20948_ACCEL_XOUT_H, buf, 12);

    // Data from IMU give as high byte first, low byte second
    // Combine them so each pair of bytes becomes one signed number
    out->accel.x = (int16_t)(buf[0]  << 8 | buf[1]);
    out->accel.y = (int16_t)(buf[2]  << 8 | buf[3]);
    out->accel.z = (int16_t)(buf[4]  << 8 | buf[5]);
    out->gyro.x  = (int16_t)(buf[6]  << 8 | buf[7]);
    out->gyro.y  = (int16_t)(buf[8]  << 8 | buf[9]);
    out->gyro.z  = (int16_t)(buf[10] << 8 | buf[11]);

    // Read temperature separately (2 bytes at TEMP_OUT_H)
    uint8_t tmp[2];
    spi_read_burst(handle, ICM20948_TEMP_OUT_H, tmp, 2);
    out->temp_raw = (int16_t)(tmp[0] << 8 | tmp[1]);

    return ESP_OK;
}

// Convert raw temperature into celsius 
float icm20948_temp_celsius(int16_t temp_raw)
{
    // From ICM20948 datasheet: Temp(°C) = (TEMP_OUT / 333.87) + 21.0
    return (temp_raw / 333.87f) + 21.0f;
}
