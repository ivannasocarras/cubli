#include <math.h>

#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pin.h"
#include "motor.h"
#include "battery_monitor.h"
#include "ble_manager.h"
#include "wifi_manager.h"
#include "ws_telemetry_server.h"
#include "imu/icm20948.h"
#include "imu/imu_calibration.h"
#include "imu/imu_calibration_storage.h"
#include "imu/orientation_task.h"
#include "imu/rock_test.h"
#include "imu/corner_rock_test.h"
#include "wheel_axis_test.h"
#include "reaction_wheel_task.h"
#include "motor_characterization.h"
#include "encoder_probe.h"
#include "swing_step.h"
#include "brake_kick.h"
#include "balance_task.h"
#include "corner_balance_task.h"
#include "pil_harness.h"

static const char *TAG = "CUBLI_MAIN";

// ------- Which controller owns the motors -------
// Exactly one of these may run: they all call motor_init() on the same
// LEDC channels and PCNT units, so starting two would configure the same
// hardware twice.
//
//   CUBLI_MODE_BANG_BANG   original tilt-following demo (reaction_wheel_task)
//   CUBLI_MODE_CHARACTERIZE duty-step sweep, prints CSV, then stops
//   CUBLI_MODE_SWING_STEP  one wheel speed step on the HANGING cube,
//                          to measure k = I2/J without disassembly
//                           (see motor_characterization.h - CLAMP THE CUBE)
//   CUBLI_MODE_BALANCE      single-axis LQR edge balancing (balance_task)
//   CUBLI_MODE_PIL          processor-in-the-loop: MATLAB simulates the cube
//                           and this runs the real control law on it. Drives
//                           no motors, so it is safe on a bare board.
#define CUBLI_MODE_BANG_BANG     0
#define CUBLI_MODE_CHARACTERIZE  1
#define CUBLI_MODE_BALANCE       2
#define CUBLI_MODE_PIL           3
#define CUBLI_MODE_ENCODER_PROBE 4   // raw encoder counts, spin wheels by hand
#define CUBLI_MODE_SWING_STEP    5   // hanging-cube step response -> k = I2/J
#define CUBLI_MODE_ROCK_TEST     6   // euler + raw gyro CSV, rock cube by hand
                                     // -> which gyro axis is the tilt rate
                                     //    (see imu/rock_test.h; no motors)
#define CUBLI_MODE_BRAKE_KICK    7   // spin wheel X to max, slam the brake,
                                     // log the kick -> can this cube jump?
                                     //    (see motor/brake_kick.h; CUBE ON
                                     //     THE FLOOR, area clear)
#define CUBLI_MODE_CORNER_ROCK   8   // capture the CORNER balance reference,
                                     // then stream 2-axis tilt + gyro CSV
                                     // -> validates 3D tilt sensing
                                     //    (see imu/corner_rock_test.h; no motors)
#define CUBLI_MODE_WHEEL_AXIS    9   // kick wheels with the cube standing on
                                     // an EDGE; the one that tips it lies
                                     // along the edge -> each wheel's spin
                                     // axis in the IMU frame. Cube FALLS.
#define CUBLI_MODE_CORNER_BALANCE 10 // VERTEX balancing: 3-wheel, 2-axis LQR
                                     // (see controls/corner_balance_task.h).
                                     // Needs the corner reference captured by
                                     // _CORNER_ROCK and the wheel axes from
                                     // _WHEEL_AXIS first.
                                     //    (see motor/wheel_axis_test.h)

// Change this one line to pick a mode, then rebuild + flash.
// Bring-up order is CHARACTERIZE -> (fit + regenerate gains) -> BALANCE.
#define CUBLI_MODE               CUBLI_MODE_CORNER_BALANCE

static void init_nvs(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

static void init_imu_spi_bus(void)
{
    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = SPI_MOSI_GPIO,
        .miso_io_num     = SPI_MISO_GPIO,
        .sclk_io_num     = SPI_SCLK_GPIO,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 32,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO));
}

// Loads accel calibration from flash, or runs the interactive
// 6-position calibration (and saves the result) if none is stored yet.
static void get_accel_calibration(spi_device_handle_t imu, imu_accel_calibration_t *cal)
{
    if (imu_accel_calibration_load(cal) == ESP_OK)
    {
        ESP_LOGI(TAG, "Using saved accel calibration: scale=(%.6f, %.6f, %.6f) bias=(%.3f, %.3f, %.3f)",
                 cal->scale.x, cal->scale.y, cal->scale.z,
                 cal->bias.x, cal->bias.y, cal->bias.z);
        return;
    }

    ESP_LOGW(TAG, "No saved accel calibration found - running 6-position calibration.");

    while (imu_calibrate_accelerometer(imu, cal) != ESP_OK)
    {
        ESP_LOGE(TAG, "Accel calibration failed - retrying.");
    }

    imu_accel_calibration_save(cal);
}

// Gyro bias isn't persisted (it drifts with temperature more than the
// accel scale/bias does), so it's just re-measured on every boot. The
// IMU must be held still for this - see imu_calibrate_gyro().
static void get_gyro_calibration(spi_device_handle_t imu, imu_gyro_calibration_t *cal)
{
    while (imu_calibrate_gyro(imu, cal) != ESP_OK)
    {
        ESP_LOGE(TAG, "Gyro calibration failed - retrying.");
    }
}

void app_main(void)
{
    // FIRST, before anything else. Until these pins are driven, the PWM lines
    // are undriven - and the logic is inverted, so undriven reads as FULL
    // SPEED, with START floating as "brake released". Everything below takes
    // seconds (the gyro calibration alone needs the cube held still), and the
    // wheels would be free to spin at full throttle for all of it. See
    // motor_pins_quiesce().
    motor_pins_quiesce();

    init_nvs();
    init_imu_spi_bus();

    spi_device_handle_t imu;
    ESP_ERROR_CHECK(icm20948_init(&imu));

    imu_accel_calibration_t accel_cal;
    get_accel_calibration(imu, &accel_cal);

    imu_gyro_calibration_t gyro_cal;
    get_gyro_calibration(imu, &gyro_cal);

    // Orientation fusion and reaction wheel control only need the
    // IMU, so they start first and unconditionally - see
    // orientation_task.c and reaction_wheel_task.c. Reaction wheel
    // control reads orientation_task's published state every cycle,
    // so it must start after orientation_task_start().
    ESP_ERROR_CHECK(orientation_task_start(imu, &accel_cal, &gyro_cal));

#if CUBLI_MODE == CUBLI_MODE_BANG_BANG
    ESP_LOGI(TAG, "Mode: BANG_BANG (tilt-following demo).");
    ESP_ERROR_CHECK(reaction_wheel_task_start());
#elif CUBLI_MODE == CUBLI_MODE_CHARACTERIZE
    ESP_LOGW(TAG, "Mode: CHARACTERIZE - the cube MUST be clamped down.");
    ESP_ERROR_CHECK(motor_characterization_task_start());
#elif CUBLI_MODE == CUBLI_MODE_BALANCE
    ESP_LOGI(TAG, "Mode: BALANCE (single-axis LQR).");
    ESP_ERROR_CHECK(balance_task_start());
#elif CUBLI_MODE == CUBLI_MODE_PIL
    // No motors are touched in this mode; the console belongs to the harness.
    ESP_ERROR_CHECK(pil_harness_task_start());
#elif CUBLI_MODE == CUBLI_MODE_ENCODER_PROBE
    ESP_LOGW(TAG, "Mode: ENCODER_PROBE - spin each wheel by hand, watch counts.");
    ESP_ERROR_CHECK(encoder_probe_task_start());
#elif CUBLI_MODE == CUBLI_MODE_SWING_STEP
    ESP_LOGW(TAG, "Mode: SWING_STEP - the cube must HANG from the pivot edge.");
    ESP_ERROR_CHECK(swing_step_task_start());
#elif CUBLI_MODE == CUBLI_MODE_ROCK_TEST
    ESP_LOGW(TAG, "Mode: ROCK_TEST - rock the cube about its balance edge by hand.");
    ESP_ERROR_CHECK(rock_test_task_start());
#elif CUBLI_MODE == CUBLI_MODE_BRAKE_KICK
    ESP_LOGW(TAG, "Mode: BRAKE_KICK - cube on the FLOOR, clear the area.");
    ESP_ERROR_CHECK(brake_kick_task_start());
#elif CUBLI_MODE == CUBLI_MODE_CORNER_ROCK
    ESP_LOGW(TAG, "Mode: CORNER_ROCK - capture the corner reference, then rock the cube on that corner.");
    ESP_ERROR_CHECK(corner_rock_test_task_start());
#elif CUBLI_MODE == CUBLI_MODE_WHEEL_AXIS
    ESP_LOGW(TAG, "Mode: WHEEL_AXIS - stand the cube on an edge; kicks will knock it over.");
    ESP_ERROR_CHECK(wheel_axis_test_task_start());
#elif CUBLI_MODE == CUBLI_MODE_CORNER_BALANCE
    ESP_LOGW(TAG, "Mode: CORNER_BALANCE - vertex balancing on three wheels.");
    ESP_ERROR_CHECK(corner_balance_task_start());
#else
#error "CUBLI_MODE must be one of CUBLI_MODE_BANG_BANG / _CHARACTERIZE / _BALANCE / _PIL / _ENCODER_PROBE / _SWING_STEP / _ROCK_TEST / _BRAKE_KICK / _CORNER_ROCK / _WHEEL_AXIS / _CORNER_BALANCE"
#endif

    // Battery monitoring is best-effort like the transports: an ADC
    // failure costs the voltage readout, never balancing. Until the
    // sense divider is actually soldered to GPIO1 the pin floats and
    // the reported voltage is meaningless - wire it before trusting
    // the app's battery display.
    esp_err_t battery_ret = battery_monitor_start();
    if (battery_ret != ESP_OK)
    {
        ESP_LOGW(TAG, "Battery monitor init failed (%s) - continuing without voltage telemetry.",
                 esp_err_to_name(battery_ret));
    }

#if CUBLI_MODE == CUBLI_MODE_CHARACTERIZE || CUBLI_MODE == CUBLI_MODE_WHEEL_AXIS || \
    CUBLI_MODE == CUBLI_MODE_PIL || CUBLI_MODE == CUBLI_MODE_CORNER_BALANCE
    // CORNER_BALANCE: radios off while the vertex controller is being developed.
    // Nothing needs them - the task auto-arms, so no app command is required to
    // start, and stopping is tilting the cube past the cutoff. What they cost is
    // real: three wheels accelerating together is the worst case for the 3.3 V
    // rail (a single wheel plus WiFi start-up already browned it out on
    // 2026-09-21), their log lines interleave with the run data, and the radio
    // tasks compete for CPU with a 200 Hz control loop. Battery monitoring stays
    // on - it is a safety trip, and with WiFi off its ADC is unconstrained.
    // Turn them back on when the cube balances and the app needs telemetry.
    //
    // PIL: the harness owns the console. BLE and WiFi bring-up dumps dozens of
    // log lines, and they land INTERLEAVED with the synchronous request/reply
    // exchange - which is exactly what broke the first corner PIL run
    // (2026-09-28): MATLAB stopped scanning after 10 noise lines and reported
    // "no reply" while the board was answering every query correctly.
    //
    // No radios in the motor test modes either. The sweep is already spinning a wheel
    // by the time WiFi would start, and the radio's startup current spike on
    // top of a running motor browned out the 3.3 V rail (2026-09-21): reset,
    // sweep restarts, loop. The sweep only needs the serial console anyway.
    ESP_LOGW(TAG, "BLE and WiFi left off in this mode (rail headroom, clean console).");
#else
    // BLE is brought up last and is best-effort: a radio/stack
    // failure here is logged, not ESP_ERROR_CHECK'd, so it can never
    // take down orientation or motor control. The board balances
    // fine with no phone ever connected - BLE only adds telemetry
    // streaming and, in the future, remote control on top.
    esp_err_t ble_ret = ble_manager_init();
    if (ble_ret != ESP_OK)
    {
        ESP_LOGE(TAG, "BLE init failed (%s) - continuing without Bluetooth telemetry.", esp_err_to_name(ble_ret));
    }

    // WiFi + WebSocket telemetry mirrors BLE: best-effort, never
    // allowed to take down balancing. It exists so the app can stream
    // telemetry inside Expo Go, which has no Bluetooth support. The
    // server starts even before WiFi associates - it just has no
    // clients until the network is up.
    esp_err_t wifi_ret = wifi_manager_init();
    if (wifi_ret != ESP_OK)
    {
        ESP_LOGW(TAG, "WiFi init failed (%s) - continuing without WiFi telemetry.", esp_err_to_name(wifi_ret));
    }
    else
    {
        esp_err_t ws_ret = ws_telemetry_server_start();
        if (ws_ret != ESP_OK)
        {
            ESP_LOGE(TAG, "WebSocket server failed (%s) - continuing without WiFi telemetry.", esp_err_to_name(ws_ret));
        }
    }
#endif

    // Nothing else in the pipeline logs anything periodically - both
    // orientation_task and reaction_wheel_task update their state
    // silently in the background. Without this, the monitor goes
    // quiet after boot with no way to tell the board is still alive
    // or to see what the IMU is actually reporting.
    while (1)
    {
#if CUBLI_MODE == CUBLI_MODE_PIL || CUBLI_MODE == CUBLI_MODE_CORNER_ROCK || \
    CUBLI_MODE == CUBLI_MODE_WHEEL_AXIS || CUBLI_MODE == CUBLI_MODE_CORNER_BALANCE
        // Stay off the console: the harness owns it, and a periodic log line
        // in the middle of a request/reply exchange is just noise the host has
        // to filter out. CORNER_ROCK prints its own prompts, which a line per
        // second of orientation buries.
        vTaskDelay(pdMS_TO_TICKS(1000));
#else
        imu_telemetry_t telemetry;
        orientation_task_get_latest(&telemetry);
        // vbat 0.0 means the sense divider isn't wired (or reads nothing):
        // motor strength tracks pack voltage, so a sagging pack shows up as
        // a "weaker" cube long before anything else looks wrong.
        ESP_LOGI(TAG, "Orientation (deg): roll=%.1f pitch=%.1f yaw=%.1f | vbat=%.2f V",
                 telemetry.euler.roll * (180.0f / (float)M_PI),
                 telemetry.euler.pitch * (180.0f / (float)M_PI),
                 telemetry.euler.yaw * (180.0f / (float)M_PI),
                 battery_monitor_get_voltage());
        vTaskDelay(pdMS_TO_TICKS(1000));
#endif
    }
}
