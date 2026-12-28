#pragma once
// ─── STAND-IN FOR PROS AND LEMLIB ───────────────────────────────────────────
// The preview compiles the real headers in include/pidtestsuite on a computer.
// This file supplies the few PROS and LemLib names they use. The screen calls
// draw into an image; motors and sensors return made-up values. Robot motion
// here only has to end near its target so the screens have numbers to show.
// It says nothing about how a real robot would drive.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <string>
#include <vector>

// brain_ui.h draws its own letters, so it tells the preview what it wrote and where.
namespace preview {
void textDrawn(int boxX, int boxY, int boxW, int boxH, int inkX, int inkW, uint32_t back, const char* text);
}
#define UI_TEXT_DRAWN(...) preview::textDrawn(__VA_ARGS__)

namespace pros {

enum text_format_e_t { E_TEXT_SMALL = 0, E_TEXT_MEDIUM, E_TEXT_LARGE, E_TEXT_MEDIUM_CENTER, E_TEXT_LARGE_CENTER };
enum last_touch_e_t { E_TOUCH_RELEASED = 0, E_TOUCH_PRESSED, E_TOUCH_HELD, E_TOUCH_ERROR };
struct screen_touch_status_s_t {
    last_touch_e_t touch_status;
    int16_t x, y;
    int32_t press_count, release_count;
};

uint32_t millis();
void delay(uint32_t ms);

namespace screen {
void set_pen(uint32_t color);
void set_eraser(uint32_t color);
uint32_t get_pen();
uint32_t get_eraser();
void erase();
void draw_line(int x0, int y0, int x1, int y1);
void draw_rect(int x0, int y0, int x1, int y1);
void fill_rect(int x0, int y0, int x1, int y1);
void erase_rect(int x0, int y0, int x1, int y1);
void draw_circle(int x, int y, int radius);
void fill_circle(int x, int y, int radius);
void print(text_format_e_t size, int x, int y, const char* fmt, ...) __attribute__((format(printf, 4, 5)));
uint32_t copy_area(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint32_t* buf, int32_t stride);
screen_touch_status_s_t touch_status();
}  // namespace screen

namespace battery {
int get_voltage();
double get_capacity();
}  // namespace battery

enum controller_id_e_t { E_CONTROLLER_MASTER = 0 };
enum controller_digital_e_t {
    E_CONTROLLER_DIGITAL_L1 = 6, E_CONTROLLER_DIGITAL_L2, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2,
    E_CONTROLLER_DIGITAL_UP, E_CONTROLLER_DIGITAL_DOWN, E_CONTROLLER_DIGITAL_LEFT, E_CONTROLLER_DIGITAL_RIGHT,
    E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_Y, E_CONTROLLER_DIGITAL_A
};

class Controller {
public:
    explicit Controller(controller_id_e_t) {}
    bool get_digital(controller_digital_e_t button);
    bool get_digital_new_press(controller_digital_e_t button);
    int get_analog(int) { return 0; }
    void print(int line, int col, const char* fmt, ...) __attribute__((format(printf, 4, 5)));
    void clear() {}
    void clear_line(int) {}
    void rumble(const char*) {}
};

enum class MotorBrake { coast = 0, brake = 1, hold = 2, invalid = INT32_MAX };
enum class MotorGears { red = 0, green = 1, blue = 2, invalid = INT32_MAX };
enum class MotorUnits { degrees = 0, rotations = 1, counts = 2, invalid = INT32_MAX };

class Motor {
public:
    double get_temperature() const;
    double get_position() const { return 0; }
    void move(int) {}
    void move_voltage(int) {}
    void brake() {}
    void set_brake_mode(int) {}
};

class MotorGroup {
public:
    std::vector<double> get_position_all() const;
    std::vector<MotorGears> get_gearing_all() const { return {3, MotorGears::blue}; }
    std::vector<MotorUnits> get_encoder_units_all() const { return {3, MotorUnits::degrees}; }
    std::vector<MotorBrake> get_brake_mode_all() const { return {3, MotorBrake::hold}; }
    void set_brake_mode_all(MotorBrake) {}
    void set_brake_mode(MotorBrake, int = 0) {}
    void move(int) {}
};

class IMU {
public:
    double get_heading() const;
    double get_rotation() const { return get_heading(); }
    void set_heading(double) {}
    bool is_calibrating() const { return false; }
};
using Imu = IMU;

class Rotation {
public:
    void reset() {}
    void reset_position() {}
    int get_position() const;
    int get_velocity() const { return 0; }
    int get_port() const { return 10; }
    bool is_installed() const { return true; }
};

}  // namespace pros

#define PROS_ERR INT32_MAX
#define TEXT_SMALL pros::E_TEXT_SMALL
#define TEXT_MEDIUM pros::E_TEXT_MEDIUM
#define TEXT_LARGE pros::E_TEXT_LARGE
#define DIGITAL_L1 pros::E_CONTROLLER_DIGITAL_L1
#define DIGITAL_L2 pros::E_CONTROLLER_DIGITAL_L2
#define DIGITAL_R1 pros::E_CONTROLLER_DIGITAL_R1
#define DIGITAL_R2 pros::E_CONTROLLER_DIGITAL_R2
#define DIGITAL_UP pros::E_CONTROLLER_DIGITAL_UP
#define DIGITAL_DOWN pros::E_CONTROLLER_DIGITAL_DOWN
#define DIGITAL_LEFT pros::E_CONTROLLER_DIGITAL_LEFT
#define DIGITAL_RIGHT pros::E_CONTROLLER_DIGITAL_RIGHT
#define DIGITAL_X pros::E_CONTROLLER_DIGITAL_X
#define DIGITAL_B pros::E_CONTROLLER_DIGITAL_B
#define DIGITAL_Y pros::E_CONTROLLER_DIGITAL_Y
#define DIGITAL_A pros::E_CONTROLLER_DIGITAL_A
#define MOTOR_BRAKE_COAST 0
#define MOTOR_BRAKE_BRAKE 1
#define MOTOR_BRAKE_HOLD 2

namespace lemlib {

struct Pose { float x = 0, y = 0, theta = 0; };
struct MoveToPointParams { bool forwards = true; float maxSpeed = 127, minSpeed = 0, earlyExitRange = 0; };
struct TurnToHeadingParams { int maxSpeed = 127, minSpeed = 0; float earlyExitRange = 0; };
struct ControllerSettings { float kP = 0, kI = 0, kD = 0, windupRange = 0; };
struct PID { PID() = default; PID(float, float, float, float = 0, bool = false) {} };

struct Drivetrain {
    pros::MotorGroup *leftMotors, *rightMotors;
    float trackWidth, wheelDiameter, rpm;
};

class TrackingWheel {
public:
    float getDistanceTraveled();
    float getOffset() { return 0; }
};

class Chassis {
public:
    PID lateralPID, angularPID;
    void setPose(float x, float y, float theta, bool = false);
    Pose getPose(bool = false, bool = false);
    void turnToHeading(float theta, int timeout, TurnToHeadingParams = {}, bool async = true);
    void moveToPoint(float x, float y, int timeout, MoveToPointParams = {}, bool async = true);
    void cancelMotion();
    void cancelAllMotions() { cancelMotion(); }
    bool isInMotion();
    void waitUntilDone();
    void calibrate(bool = true) {}
    void tank(int, int, bool = true) {}
    void arcade(int, int, bool = false, float = 0.5f) {}
};

}  // namespace lemlib

extern pros::Controller controller;
