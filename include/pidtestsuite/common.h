#pragma once

#include "main.h"
#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include <cmath>
#include <cstdio>
#include <new>

// Shared extern references used across PID test suite modules
extern pros::Controller controller;
extern lemlib::Chassis chassis;
extern pros::IMU imu;

extern pros::Motor L1, L2, L3;
extern pros::Motor R1, R2, R3;

extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;
extern pros::Rotation verticalEncoder;

// Change a chassis PID's gains at runtime.
// LemLib's PID keeps its gains const and has no setter, so rebuild the PID in
// place with the same settings lemlib::Chassis gives it at construction. This
// works with an unmodified LemLib; do not rely on edits to lemlib/pid.hpp.
inline void setPIDGains(lemlib::PID& pid, const lemlib::ControllerSettings& settings,
                        float kP, float kI, float kD) {
    const float windupRange = settings.windupRange;
    pid.~PID();
    new (&pid) lemlib::PID(kP, kI, kD, windupRange, true);
}
