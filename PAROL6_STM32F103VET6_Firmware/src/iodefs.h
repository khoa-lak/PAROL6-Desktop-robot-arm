#ifndef IODEFS_F103_H
#define IODEFS_F103_H

#include <Arduino.h>

// ============================================================================
// STM32F103VET6 PIN MAPPING (User Hardware Configuration)
// ============================================================================

// --- 6 Limit / Sensor Inputs ---
#define LIMIT1 PE6    // Joint 1 sensor
#define LIMIT2 PE5    // Joint 2 sensor
#define LIMIT3 PE4    // Joint 3 sensor
#define LIMIT4 PE3    // Joint 4 sensor
#define LIMIT5 PE2    // Joint 5 sensor
#define LIMIT6 PE1    // Joint 6 sensor

// --- 3 Shared Enable Pins (2 steppers per Enable) ---
#define EN_PAIR_1_2 PB4
#define EN_PAIR_3_4 PD0
#define EN_PAIR_5_6 PC9

// --- 6 Stepper Outputs (DIR - STEP - EN) ---
// Step 1 (Joint 1)
#define DIR1  PB8
#define STEP1 PB5
#define EN1   EN_PAIR_1_2

// Step 2 (Joint 2)
#define DIR2  PE0
#define STEP2 PB9
#define EN2   EN_PAIR_1_2

// Step 3 (Joint 3)
#define DIR3  PD4
#define STEP3 PD3
#define EN3   EN_PAIR_3_4

// Step 4 (Joint 4)
#define DIR4  PD2
#define STEP4 PD1
#define EN4   EN_PAIR_3_4

// Step 5 (Joint 5)
#define DIR5  PC12
#define STEP5 PC11
#define EN5   EN_PAIR_5_6

// Step 6 (Joint 6)
#define DIR6  PC10
#define STEP6 PA15
#define EN6   EN_PAIR_5_6

// --- Driver & Sensor Polarity ---
// Standard stepper drivers (A4988/DRV8825/TMC2209/TB6600): EN = LOW enables motor
#define EN_ACTIVE_LEVEL   LOW
#define EN_INACTIVE_LEVEL HIGH

// Sensor active state: LOW when using INPUT_PULLUP + NPN NO / microswitch to GND
#define LIMIT_INPUT_MODE  INPUT_PULLUP
#define LIMIT_ACTIVE_STATE LOW

// --- Default Kinematics / Steps-per-degree (adjust to match your gearboxes & microstepping) ---
// Example at 1/16 microstep (3200 steps/rev = 8.8889 steps/deg at motor shaft) * gear ratio
static const float STEPS_PER_DEG[6] = {
  56.8889f,  // J1 (e.g. 6.4:1 * 3200 / 360)
  177.7778f, // J2 (e.g. 20:1 * 3200 / 360)
  160.8889f, // J3 (e.g. 18.1:1 * 3200 / 360)
  35.5556f,  // J4 (e.g. 4:1 * 3200 / 360)
  35.5556f,  // J5 (e.g. 4:1 * 3200 / 360)
  88.8889f   // J6 (e.g. 10:1 * 3200 / 360)
};

// Set true for any axis whose physical positive direction is reversed
static const bool DIR_INVERT[6] = {false, false, false, false, false, false};

// Software joint limits (deg) from Home 0: J1 [-300..0], J2 [0..130], J3 [-200..0], J4 [-180..180], J5 [-300..0], J6 [-180..180]
static const float JOINT_MIN_DEG[6] = {-300.0f,   0.0f, -200.0f, -180.0f, -300.0f, -180.0f};
static const float JOINT_MAX_DEG[6] = {   0.0f, 130.0f,    0.0f,  180.0f,    0.0f,  180.0f};

#endif // IODEFS_F103_H
