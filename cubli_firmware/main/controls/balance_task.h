#pragma once

#include "esp_err.h"

// ------- Single-axis (edge) balancing controller -------
// Closes the LQR loop designed in cubli_LQR_controller/edge_balance_model.m
// around ONE reaction wheel, for balancing on an edge. Corner balancing
// (three wheels, eight states) comes after this works.
//
// The gain is a wheel SPEED-setpoint controller, not a torque controller:
// the Nidec's internal driver regulates speed, so the loop outputs a
// commanded wheel speed which is mapped to duty through the effort->speed
// curve measured by motor_characterization. Feeding a torque-input gain to
// a speed-controlled wheel is the usual reason these never balance.
//
// Run this INSTEAD OF reaction_wheel_task_start(): both own the motors.
// orientation_task_start() must already be running - this reads
// orientation_task_get_latest() every cycle.
//
// SAFETY: the loop only engages once the cube is held near its balance
// point, and latches into a FAULT state (wheel braked) on excess tilt,
// wheel overspeed, a frozen IMU, or a flat battery. A fault is sticky:
// it stays until the board is reset.
esp_err_t balance_task_start(void);

typedef enum
{
    BALANCE_STATE_CAPTURE,  // measuring the balance point (first boot only)
    BALANCE_STATE_IDLE,     // waiting to be placed near the balance point
    BALANCE_STATE_SPINUP,   // biased scheme only: bringing the wheel to bias
    BALANCE_STATE_ACTIVE,   // closed loop running
    BALANCE_STATE_FAULT,    // tripped; wheel braked until reset
} balance_state_t;

typedef enum
{
    BALANCE_FAULT_NONE,
    BALANCE_FAULT_TILT,         // tipped past the cutoff
    BALANCE_FAULT_WHEEL_SPEED,  // wheel ran away / momentum saturated
    BALANCE_FAULT_IMU_STALE,    // orientation task stopped publishing
    BALANCE_FAULT_BATTERY,      // pack below the cutoff
} balance_fault_t;

// Published every control cycle for the telemetry transports.
// theta is measured from the BALANCE POINT, not from euler zero.
typedef struct
{
    balance_state_t state;
    balance_fault_t fault;
    float theta_rad;            // tilt error from balance point
    float theta_dot_rad_s;      // tilt rate (gyro)
    float wheel_omega_rad_s;    // measured wheel speed, signed
    float omega_cmd_rad_s;      // controller output before mapping
    float effort_pct;           // what was actually commanded, 0..100
} balance_telemetry_t;

// Thread-safe copy of the most recent control cycle. All zeros until
// balance_task_start() has run.
void balance_task_get_telemetry(balance_telemetry_t *out);
