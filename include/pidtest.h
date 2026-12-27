#pragma once

// PID Test Suite - Separate library for PID tuning and validation tools
// Extracted from auton.cpp (branch: user/Parth/PIDTestSuite)

// Simple PID tuning routines
extern void lateralPIDTuning();
extern void angularPIDTuning();

// Guided interactive PID tuning (touchscreen-based)
extern void guidedAngularPIDTuning();
extern void guidedLateralPIDTuning();

// IMU validation suite (4 automated tests)
extern void validateIMU();

// Combined PID validation (7 sub-tests: lateral + angular together)
extern void combinedPIDValidation();

// Touchscreen menu to select tuning/validation tools
extern void tuningMenu();
