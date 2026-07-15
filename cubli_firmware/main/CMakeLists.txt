idf_component_register(
    SRCS
        # IMU FIRMWARE
            "imu/icm20948.c"
            "imu/imu_calibration.c"
            "imu/imu_calibration_storage.c"
            "imu/imu_unit_conversion.c"
            "imu/orientation_task.c"

            # IMU ORIENTATION
                "imu/orientation/imu_accelerometer.c"
                "imu/orientation/imu_gyro.c"
                "imu/orientation/complementary_filter.c"
                "imu/orientation/madgwick.c"

        "main.c"
        "motor.c"
        "reaction_wheel_task.c"
        "ble_manager.c"
        "ble_telemetry_service.c"
        "wifi_manager.c"
        "ws_telemetry_server.c"
    INCLUDE_DIRS
        "."
        "imu"
        "imu/orientation"
    PRIV_REQUIRES
        "nvs_flash"
        "driver"
        "esp_timer"
        "bt"
        "esp_wifi"
        "esp_netif"
        "esp_event"
        "esp_http_server"
)