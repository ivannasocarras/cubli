idf_component_register(
    SRCS
        # IMU FIRMWARE
            "imu/icm20948.c"
            "imu/imu_calibration.c"
            "imu/imu_calibration_storage.c"
            "imu/imu_unit_conversion.c"
            "imu/orientation_task.c"
            "imu/rock_test.c"
            "imu/corner_tilt.c"
            "imu/corner_rock_test.c"
            # IMU ORIENTATION
                "imu/orientation/imu_accelerometer.c"
                "imu/orientation/imu_gyro.c"
                "imu/orientation/complementary_filter.c"
                "imu/orientation/madgwick.c"
        # BATTERY MONITOR
            "battery_monitor/battery_monitor.c"
        # BLUETOOTH
            "bluetooth/ble_manager.c"
            "bluetooth/ble_telemetry_service.c"
        # WIFI
            "wifi/wifi_manager.c"
            "wifi/ws_telemetry_server.c"
        # MOTOR - driving the hardware and measuring what it does
            "motor/motor.c"
            "motor/motor_characterization.c"
            "motor/encoder_probe.c"
            "motor/swing_step.c"
            "motor/brake_kick.c"
            "motor/wheel_axis_test.c"
            "motor/wheel_axis_edge.c"
        # CONTROLS - deciding what the wheels should do
            "controls/balance_control.c"
            "controls/corner_balance_control.c"
            "controls/corner_balance_task.c"
            "controls/balance_task.c"
            "controls/balance_storage.c"
            "controls/cube_mode.c"
            "controls/pil_harness.c"
            "controls/pil_protocol.c"
            "controls/reaction_wheel_task.c"
        # MAIN FILE
            "main.c"
    INCLUDE_DIRS
        "."
        "imu"
            "imu/orientation"
        "battery_monitor"
        "bluetooth"
        "wifi"
        "motor"
        "controls"
    PRIV_REQUIRES
        "nvs_flash"
        "driver"
        "esp_adc"
        "esp_timer"
        "bt"
        "esp_wifi"
        "esp_netif"
        "esp_event"
        "esp_http_server"
)