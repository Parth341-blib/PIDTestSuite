# PID Test Suite

An interactive PID tuner for VEX V5 robots that use [PROS](https://pros.cs.purdue.edu) and [LemLib](https://lemlib.readthedocs.io). It runs on the V5 brain: you pick a tool from a touchscreen menu, the robot drives a test, and the screen walks you through adjusting kP and kD.

The tools are:

1. **IMU** (IMU validation): checks that the inertial sensor is mounted and reading correctly
2. **TURN** (angular PID tuning): tunes turning
3. **DRIVE** (lateral PID tuning): tunes driving straight
4. **PATH** (combined validation): tests both sets of gains together
5. **HEALTH**: battery and drive motor temperatures
6. **PUSH** (push check): you push the robot by hand and it tells you if the odom pod has a build problem ([PUSH_CHECK.md](PUSH_CHECK.md))

> **Beta.** Known bugs are still being fixed. Check the gains it gives you before relying on them, and keep the area around the robot clear, because the tests drive it on its own.

## What your robot needs

- PROS kernel 4.1 and LemLib 0.5.4 (the versions this is built with)
- A six-motor drive, three motors per side
- An inertial sensor and a vertical tracking wheel on a rotation sensor
- Optional: an SD card in the brain, for the test logs

## Install

1. Download `PIDTestSuite@<version>.zip` from this repository's Releases page.
2. In a terminal, in the folder you downloaded it to, run `pros c fetch PIDTestSuite@<version>.zip`.
3. In your PROS project's folder, run `pros c apply PIDTestSuite`.

To update, do the same with the newer zip. Updates replace the files in `include/pidtestsuite`, so don't edit those.

## Set up your code

The suite finds your robot through global variables, so these names have to match exactly. This is a complete `src/main.cpp` that compiles; change the ports and measurements to yours.

```cpp
#include "main.h"
#include "lemlib/api.hpp"
#include "pidtestsuite/tuning_menu.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::IMU imu(1);
pros::Rotation verticalEncoder(2);
pros::Motor L1(-3), L2(-4), L3(-5), R1(6), R2(7), R3(8);
pros::MotorGroup left({-3, -4, -5}), right({6, 7, 8});
lemlib::Drivetrain drivetrain(&left, &right, 11, lemlib::Omniwheel::NEW_325, 450, 2);
lemlib::ControllerSettings lateral_controller(5, 0, 20, 0, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angular_controller(5, 0, 20, 0, 1, 100, 3, 500, 0);
lemlib::TrackingWheel verticalTrackingWheel(&verticalEncoder, lemlib::Omniwheel::NEW_275, 0);
lemlib::OdomSensors sensors(&verticalTrackingWheel, nullptr, nullptr, nullptr, &imu);
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);
void initialize() { chassis.calibrate(); }
void disabled() {}
void competition_initialize() {}
void autonomous() {}
void opcontrol() { tuningMenu(); }
```

If your project already has these objects under other names, rename them or the suite won't link. Call `tuningMenu()` only while you are tuning, and take it out of `opcontrol()` before a match. It keeps control until you tap EXIT.

When you are happy with the results, copy the gains from the screen into your `lateral_controller` and `angular_controller`. They are not saved when the program stops.

[PID_TUNING_WORKFLOW.md](PID_TUNING_WORKFLOW.md) goes through the tuning steps in order.

## Working on the suite

This repository is a full PROS project for one robot. The suite itself is the headers in `include/pidtestsuite`; `src` is that robot's code and isn't part of the package.

- `pros make` builds the project and `pros upload` puts it on the brain.
- `pros make package` builds the zip for other teams.
- `make -C tools/brain-preview live` shows the brain screens in your browser, so you can check a change without downloading to the robot. Every push also builds this as one HTML file, `brain-preview`, under that run in the Actions tab ([details](tools/brain-preview/README.md)).
- `tools/brain-font/make_font.py` draws the letters and icons in `ui_font.h`. Run it (it needs Python and Pillow) only to change those.
- `g++ -std=c++17 -Iinclude tests/odom_health_test.cpp -o odom_health_test && ./odom_health_test` tests the push check logic on a computer.
- To release, raise `SUITE_VERSION` in the makefile, commit, then push a matching tag such as `v0.1.0`. GitHub Actions builds the zip and adds it to Releases.

## License

The suite is under the [MIT license](LICENSE). The letters on the screens are Barlow Semi Condensed, under the [SIL Open Font License](tools/brain-font/OFL.txt), which is also in `ui_font.h`. The PROS, LemLib, okapilib and fmt files in this repository belong to their own projects and keep their own licenses.
