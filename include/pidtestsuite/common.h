#pragma once

#include "main.h"
#include "drive.h"
#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include <cmath>
#include <cstdio>

// Shared extern references used across PID test suite modules
extern pros::Controller controller;
extern lemlib::Chassis chassis;
extern pros::IMU imu;

extern pros::Motor L1, L2, L3;
extern pros::Motor R1, R2, R3;

extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;
extern pros::Rotation verticalEncoder;
