#pragma once
#include <stdint.h>

// Confirmed wiring, 2026-10-28: classic Nano, SG90 D9,
// 5 V 28BYJ-48 + ULN2003 IN1..IN4 on D2..D5.
namespace ScanConfig {
constexpr uint8_t SERVO_PIN = 9;
constexpr uint8_t STEPPER_PINS[4] = {2, 3, 4, 5};

// Full-cone scan enabled at the user's request, 2026-10-28.
constexpr bool ENABLE_MOTOR_OUTPUT = true;
// Selects the user's initial angle mappings, NOT complete dynamic validation.
constexpr bool USE_REPORTED_CALIBRATION = true;
// Startup POLICY, not a claim that firmware has detected a physical home:
// operator must align BOTH axes to (theta=90, phi=0) BEFORE each power-on/reset.
// The aligned start is the software reference. There is no home sensor.
constexpr bool USE_MANUAL_START_REFERENCE = true;

constexpr float RADIUS_DEG = 60.0f; // Off-axis cone radius, NOT theta/phi radius
constexpr float PHASE_RATE_RAD_S = 3.141592654f; // Experimental: steady one petal/s
constexpr float PHASE_RAMP_S = 5.0f;
constexpr uint32_t UPDATE_MS = 10;
constexpr uint32_t STARTUP_HOLD_MS = 3000;
constexpr uint32_t FRESH_FRAME_MS = 150; // Design threshold for assumed 100 Hz

// D6 -> normally-open button/shorting wire -> GND; internal pull-up, active low.
// Fresh press: brake/return/pause; fresh press at home: restart from center.
constexpr uint8_t PAUSE_BUTTON_PIN = 6;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr float PAUSE_BRAKE_S = 0.5f;
// Unverified return-motion design limits (not measured motor capabilities).
constexpr float RETURN_MAX_STEP_RATE_S = 200.0f;
constexpr float RETURN_STEP_ACCEL_S2 = 200.0f;
constexpr float RETURN_MAX_THETA_RATE_DEG_S = 20.0f;
constexpr float RETURN_THETA_ACCEL_DEG_S2 = 60.0f;
constexpr float RETURN_MIN_DURATION_S = 0.5f;
constexpr uint32_t RETURN_CENTER_HOLD_MS = 500;
constexpr uint32_t RETURN_TIMEOUT_MARGIN_MS = 2000;

// Provisional fit, 2026-10-28: user reports pulse/theta pairs
// (500 us,0 deg), (1500 us,90 deg), (2500 us,180 deg), AFTER remounting.
// Not a factory specification or complete calibration: verify intermediate
// angles, backlash, timing, waveform/configuration and mechanical clearance.
// Linear map is a minimal concentric-axis model; +theta points down.
constexpr int SERVO_CENTER_US = 1500;
constexpr float SERVO_US_PER_THETA_DEG = 100.0f/9.0f; // +11.111111 us/deg, provisional
// Rounded model envelope for the requested theta=30..150 deg; this is a
// provisional operating window, NOT a measured mechanical safety boundary.
constexpr int SERVO_MIN_US = 833;
constexpr int SERVO_MAX_US = 2167;
// Beam self-occlusion, v2 carrier (2026-12-05, cad/build_gimbal.py lu_raise 38 / lu_fwd 15): the beam now
// clears the gimbal down to firmware theta 167 (77 deg below level; conservative whole-front-face model).
// THETA_MAX_DEG could therefore go above 150 for more downward look, but keep 150 until the real SG90
// travel on the printed bracket is measured. (Corridor scan simulation, 2026-12-06: theta 165 gave no gain.) (v1 carrier was occluded beyond theta 115..129.)
constexpr float THETA_MIN_DEG = 30.0f;
constexpr float THETA_MAX_DEG = 150.0f;
constexpr float PHI_MIN_DEG = -60.0f;
constexpr float PHI_MAX_DEG = 60.0f;
// Provisional scale, 2026-10-28: user confirms positions relative to the SAME
// forward zero: +1024 half-steps -> phi +90 deg, -1024 -> phi -90 deg.
// 360*1024/90 = 4096 half-steps/rev. This is a user-reported angular estimate,
// not a verified exact gearbox ratio. Backlash, repeatability, homing and
// reliable speed under load remain unverified.
constexpr float HALF_STEPS_PER_OUTPUT_REV = 4096.0f;
constexpr int8_t PHI_DIRECTION = 1; // Reported same sign; positive phi points LEFT
// Speed/acceleration limits below remain uncalibrated design settings.
constexpr float MAX_STEP_RATE_S = 3000.0f; // Experimental command budget, NOT measured
constexpr float STEP_ACCEL_S2 = 60000.0f; // Reference acceleration fault threshold
constexpr float MAX_STEP_LAG_DEG = 2.0f; // Software tracking error, not feedback
constexpr float MAX_THETA_RATE_DEG_S = 300.0f;
constexpr float MAX_THETA_ACCEL_DEG_S2 = 5000.0f;
}
