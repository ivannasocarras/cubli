#pragma once

#include <stdbool.h>

// ------- The balancing control law, as a pure function -------
// Deliberately separated from balance_task.c so the same code can be driven
// by the real 200 Hz task AND by the processor-in-the-loop harness, where
// MATLAB simulates the cube and this decides what the wheel should do. If the
// control law lived inside the FreeRTOS task it could not be tested without
// the hardware, and a PIL copy of it would drift out of sync with the real one.
//
// No hardware access, no hidden state: the only state the law carries between
// calls is the latched direction, which is passed in and returned.

// ---------------- Controller gains ----------------
// From edge_balance_model.m's firmware export block. PLACEHOLDERS until the
// cube is measured and characterized.
extern const float LQR_K[3];    // [theta, theta_dot, wheel_omega]

// ---------------- Actuator mapping ----------------
// Effort -> speed line from fit_motor_characterization (w_ss = slope*effort +
// intercept), inverted to turn a speed command into an effort percent.
#define BALANCE_SPD_MAP_SLOPE       3.3995f  // MEASURED, R^2=0.9983
#define BALANCE_SPD_MAP_INTERCEPT   -0.572f  // MEASURED

#define BALANCE_WHEEL_OMEGA_MAX     317.0f  // rad/s, MEASURED (was 800)

// Below this commanded speed just stop the wheel rather than chase a command
// the driver cannot resolve. Unbiased scheme only.
#define BALANCE_CMD_DEADBAND_RAD_S  8.0f

// Direction hysteresis. Near equilibrium the command dances across zero, and
// every sign flip is a hard reversal that the Nidec driver takes as a current
// spike. Only flip once the command is decisively the other way.
#define BALANCE_DIR_HYST_RAD_S      20.0f

// ---------------- Biased-wheel fallback ----------------
// Set BALANCE_USE_WHEEL_BIAS to 1 to hold the wheel spinning at a nonzero
// speed and modulate corrections around it, instead of regulating the wheel
// toward zero. Use it if the sweep shows a large deadzone or a high minimum
// speed: balancing needs small bidirectional corrections, and a speed-
// controlled BLDC is worst at exactly that near zero, where every correction
// is a direction reversal.
//
// The gain is reused unchanged: a wheel at CONSTANT speed exerts no reaction
// torque - only changes in speed do - so (theta=0, omega=bias) is a real
// equilibrium and in shifted coordinates omega~ = omega - bias the dynamics
// are identical. The cost is momentum headroom: the command is confined to
// [min, max] instead of [-max, max], roughly halving the recovery envelope.
// edge_balance_model.m reports both so the trade can be seen before flashing.
//
// The toggle is a plain integer kept separate from the speed value: the
// preprocessor cannot evaluate floating point, so #if on a float is an error.
#define BALANCE_USE_WHEEL_BIAS      0       // 0 = regulate wheel to zero
#define BALANCE_WHEEL_BIAS_RAD_S    420.0f
#define BALANCE_WHEEL_MIN_RAD_S     40.0f   // lowest speed the driver sustains

// The bias the control law actually uses - folds to a literal 0 when the
// scheme is off, so the shifted maths reduces exactly to u = -K*x.
#if BALANCE_USE_WHEEL_BIAS
#define BALANCE_BIAS                BALANCE_WHEEL_BIAS_RAD_S
#else
#define BALANCE_BIAS                0.0f
#endif

// What the controller decided this cycle.
typedef struct
{
    float omega_cmd;    // commanded wheel speed [rad/s], after clamping
    float effort_pct;   // magnitude to drive, 0..100
    bool  dir_cw;       // direction to drive (latched through the deadband)
    bool  stopped;      // command is inside the deadband: hold the wheel still
} balance_command_t;

// Turn an already-decided wheel speed into a clamped command + direction +
// effort. Exposed separately because spin-up drives a fixed speed open-loop.
balance_command_t balance_map_speed(float omega_cmd, bool prev_dir_cw);

// Full control law: state in, actuator command out. prev_dir_cw carries the
// direction hysteresis between calls.
balance_command_t balance_control_step(float theta,
                                       float theta_dot,
                                       float omega,
                                       bool  prev_dir_cw);
