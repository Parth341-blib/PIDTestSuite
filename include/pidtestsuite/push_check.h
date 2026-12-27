#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/odom_health.h"
#include <vector>

// ─── HAND-PUSH ODOM CHECK ─────────────────────────────────────────────────
// The motors go loose and a person pushes the robot by hand. The odom pod must
// keep counting while the drive wheels roll. If it stops, the build has a
// problem, and it is better to find that now than after an hour of tuning.
//
// Your drive.cpp must define these two, as well as the ones in common.h.
extern lemlib::Drivetrain drivetrain;
extern lemlib::TrackingWheel verticalTrackingWheel;

// Reports each tap once. A finger that is already down when this is created
// does not count, so one tap cannot press buttons on two screens in a row.
class TapReader {
public:
    bool tapped(int& x, int& y) {
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        bool down = t.touch_status == pros::E_TOUCH_PRESSED || t.touch_status == pros::E_TOUCH_HELD;
        bool isNew = down && !wasDown;
        wasDown = down;
        x = t.x;
        y = t.y;
        return isNew;
    }

    bool tapped(const UIButton& b) {
        int x, y;
        return tapped(x, y) && inside(b, x, y);
    }

    static bool inside(const UIButton& b, int x, int y) {
        return x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1;
    }

    // Call before leaving a screen, so the next one does not see the same tap.
    static void waitForRelease() {
        for (int i = 0; i < 100; i++) {
            auto s = pros::screen::touch_status().touch_status;
            if (s != pros::E_TOUCH_PRESSED && s != pros::E_TOUCH_HELD) break;
            pros::delay(10);
        }
    }

private:
    bool wasDown = true;
};

// Lets the drive wheels roll freely, then puts the brake modes back.
class LooseDrive {
public:
    LooseDrive() {
        chassis.cancelAllMotions();
        for (int i = 0; i < 25 && chassis.isInMotion(); i++) pros::delay(10);
        loosen(*drivetrain.leftMotors, leftModes);
        loosen(*drivetrain.rightMotors, rightModes);
    }
    ~LooseDrive() {
        restore(*drivetrain.leftMotors, leftModes);
        restore(*drivetrain.rightMotors, rightModes);
    }
    LooseDrive(const LooseDrive&) = delete;
    LooseDrive& operator=(const LooseDrive&) = delete;

private:
    static void loosen(pros::MotorGroup& motors, std::vector<pros::MotorBrake>& saved) {
        saved = motors.get_brake_mode_all();
        motors.move(0);
        motors.set_brake_mode_all(pros::MotorBrake::coast);
    }
    static void restore(pros::MotorGroup& motors, const std::vector<pros::MotorBrake>& saved) {
        for (size_t i = 0; i < saved.size(); i++) {
            if (saved[i] != pros::MotorBrake::invalid) motors.set_brake_mode(saved[i], i);
        }
    }

    std::vector<pros::MotorBrake> leftModes, rightModes;
};

// Inches rolled by one side of the drive. Returns false if no motor answers.
inline bool driveSideInches(pros::MotorGroup& motors, double& inches) {
    std::vector<double> positions = motors.get_position_all();
    std::vector<pros::MotorGears> gears = motors.get_gearing_all();
    std::vector<pros::MotorUnits> units = motors.get_encoder_units_all();
    for (size_t i = 0; i < positions.size(); i++) {
        double motorRpm = gears[i] == pros::MotorGears::red   ? 100.0
                        : gears[i] == pros::MotorGears::green ? 200.0
                                                              : 600.0;
        // Read the units every time: LemLib switches some drive motors to
        // rotations when it calibrates, so the motors can differ.
        double perTurn = units[i] == pros::MotorUnits::degrees   ? 360.0
                       : units[i] == pros::MotorUnits::rotations ? 1.0
                                                                 : 180000.0 / motorRpm;
        double wheelTurns = positions[i] / perTurn * (drivetrain.rpm / motorRpm);
        positions[i] = wheelTurns * drivetrain.wheelDiameter * M_PI;
    }
    return medianReading(positions.data(), positions.size(), inches);
}

// Reads the robot once and passes the result to the monitor.
inline void samplePod(PodMonitor& monitor, double& wheelIn, double& podIn) {
    double left = 0, right = 0;
    bool leftOk = driveSideInches(*drivetrain.leftMotors, left);
    bool rightOk = driveSideInches(*drivetrain.rightMotors, right);
    bool podOk = verticalEncoder.get_position() != PROS_ERR;
    double pod = verticalTrackingWheel.getDistanceTraveled();
    podOk = podOk && verticalEncoder.get_position() != PROS_ERR;

    if (leftOk && rightOk) {
        // A pod that is not on the center line also rolls when the robot turns.
        double turn = (left - right) / drivetrain.trackWidth;
        wheelIn = (left + right) / 2.0 - verticalTrackingWheel.getOffset() * turn;
    }
    if (podOk) podIn = pod;
    monitor.update(wheelIn, podIn, leftOk && rightOk, podOk);
}

inline void logPushCheck(const PodMonitor& monitor) {
    FILE* f = fopen("/usd/push_check.csv", "a");
    if (!f) return;
    PodVerdict v = monitor.verdict();
    fprintf(f, "%lu,%s,%s,%d,%.1f,%.1f\n", (unsigned long)pros::millis(),
            v == PodVerdict::PASS ? "PASS" : v == PodVerdict::FAIL ? "FAIL" : "INCOMPLETE",
            v == PodVerdict::FAIL ? podStatusName(monitor.firstFault()) : "",
            monitor.faultCount(), monitor.forwardTravel(), monitor.backwardTravel());
    fclose(f);
}

// Runs the check until the operator taps DONE (or presses A or B).
inline PodVerdict handPushCheck() {
    UIButton btnRestart = { 10, 195, 160, 230, 0x4488FF, "RESTART", "(X)"};
    UIButton btnDone    = {320, 195, 470, 230, 0x44CC44, "DONE",    "(A)"};

    LooseDrive loose;
    TapReader taps;
    PodMonitor monitor;
    double wheelIn = 0, podIn = 0;
    double wheelZero = 0, podZero = 0;
    bool needZero = true;
    int rumbledFaults = 0;
    uint32_t lastDraw = 0;

    // Forget presses made before this screen opened.
    controller.get_digital_new_press(DIGITAL_A);
    controller.get_digital_new_press(DIGITAL_B);
    controller.get_digital_new_press(DIGITAL_X);

    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_MEDIUM, 5, 2, "=== HAND-PUSH ODOM CHECK ===");
    pros::screen::set_pen(0xFFFF00);
    uiPrint(TEXT_SMALL, 5, 24, "Motors are loose. Push the robot forward and back by hand.");
    uiPrint(TEXT_SMALL, 5, 39, "Keep all wheels on the floor and do not hit anything.");
    drawButton(btnRestart);
    drawButton(btnDone);

    while (true) {
        samplePod(monitor, wheelIn, podIn);
        if (needZero) {
            wheelZero = wheelIn;
            podZero = podIn;
            needZero = false;
        }

        if (monitor.faultCount() > rumbledFaults) {
            // The person is looking at the robot, so buzz the controller too.
            if (rumbledFaults == 0) controller.rumble("--");
            rumbledFaults = monitor.faultCount();
        }

        uint32_t now = pros::millis();
        if (now - lastDraw >= 100) {
            lastDraw = now;
            PodStatus status = monitor.status();
            PodVerdict verdict = monitor.verdict();
            // Once something failed, keep showing it even if the pod recovers.
            PodStatus shown = (verdict == PodVerdict::FAIL && status == PodStatus::OK)
                                  ? monitor.firstFault() : status;
            uint32_t color = verdict == PodVerdict::FAIL ? 0xCC2222
                           : status == PodStatus::WAITING ? 0x555555 : 0x228822;

            pros::screen::set_pen(color);
            pros::screen::fill_rect(5, 58, 475, 86);
            // Text is drawn on the eraser color, so match it to the banner.
            pros::screen::set_eraser(color);
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_MEDIUM, 12, 62, "%s",
                verdict == PodVerdict::PASS ? "PASS - POD IS WORKING" : podStatusName(shown));
            pros::screen::set_eraser(0x000000);

            uiPrint(TEXT_SMALL, 5, 90, "%-60s",
                verdict == PodVerdict::PASS ? "Good to tune. Tap DONE." : podStatusHint(shown));
            uiPrint(TEXT_SMALL, 5, 110, "Drive wheels: %7.1f in     Odom pod: %7.1f in   ",
                wheelIn - wheelZero, podIn - podZero);

            int fwdPct = std::min(100, (int)(monitor.forwardTravel() * 100 / PodMonitor::PASS_TRAVEL_IN));
            int backPct = std::min(100, (int)(monitor.backwardTravel() * 100 / PodMonitor::PASS_TRAVEL_IN));
            uiPrint(TEXT_SMALL, 5, 130, "Forward");
            drawProgressBar(80, 133, 390, 10, fwdPct, 0x44CC44, 0x333333);
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_SMALL, 5, 148, "Back");
            drawProgressBar(80, 151, 390, 10, backPct, 0x44CC44, 0x333333);

            pros::screen::set_pen(monitor.faultCount() ? (uint32_t)0xFF4444 : (uint32_t)0xAAAAAA);
            uiPrint(TEXT_SMALL, 5, 168, "Problems seen: %d   ", monitor.faultCount());

            controller.print(0, 0, "%-15s",
                verdict == PodVerdict::PASS ? "POD OK   A=Done"
                : verdict == PodVerdict::FAIL ? "POD PROBLEM!"
                                              : "Push fwd + back");
        }

        int x = 0, y = 0;
        bool tap = taps.tapped(x, y);
        bool restart = controller.get_digital_new_press(DIGITAL_X);
        bool done = controller.get_digital_new_press(DIGITAL_A);
        done = controller.get_digital_new_press(DIGITAL_B) || done;
        if (restart || (tap && TapReader::inside(btnRestart, x, y))) {
            logPushCheck(monitor);
            monitor = PodMonitor();
            rumbledFaults = 0;
            needZero = true;
        }
        if (done || (tap && TapReader::inside(btnDone, x, y))) break;

        pros::delay(20);
    }

    TapReader::waitForRelease();
    logPushCheck(monitor);
    return monitor.verdict();
}

// ─── SKIP BUTTON ──────────────────────────────────────────────────────────
// Same place on every screen, and away from READY so they are not mixed up.
inline const UIButton SKIP_BUTTON = {190, 200, 325, 235, 0xCC2222, "SKIP (X)", "push by hand"};

// Watches for SKIP while the robot is driving. Create one per motion.
class SkipWatcher {
public:
    SkipWatcher() {
        controller.get_digital_new_press(DIGITAL_X);
        drawButton(SKIP_BUTTON);
    }
    // Stays true once SKIP was tapped.
    bool pressed() {
        bool tap = taps.tapped(SKIP_BUTTON);
        bool key = controller.get_digital_new_press(DIGITAL_X);
        skipped = skipped || tap || key;
        return skipped;
    }
    // Waits for the current motion, or stops it on SKIP. Returns true for SKIP.
    bool waitMotion() {
        while (!pressed() && chassis.isInMotion()) pros::delay(10);
        if (skipped) chassis.cancelMotion();
        return skipped;
    }
    // Like pros::delay, but ends early on SKIP. Returns true for SKIP.
    bool wait(int ms) {
        uint32_t start = pros::millis();
        while (!pressed() && pros::millis() - start < (uint32_t)ms) pros::delay(10);
        return skipped;
    }

private:
    TapReader taps;
    bool skipped = false;
};

// Asks READY or SKIP before the robot drives. Returns true for SKIP.
// With autoStartSec = 0 it waits for an answer, however long that takes.
inline bool waitReadyOrSkip(int yPos, const char* message, int autoStartSec) {
    UIButton btnReady = {340, 200, 475, 235, 0x44CC44, "READY (A)", ""};
    drawButton(btnReady);
    drawButton(SKIP_BUTTON);

    controller.get_digital_new_press(DIGITAL_A);
    controller.get_digital_new_press(DIGITAL_X);
    TapReader taps;
    uint32_t start = pros::millis();
    int shownSec = -1;

    while (true) {
        int secLeft = autoStartSec - (int)((pros::millis() - start) / 1000);
        if (autoStartSec > 0 && secLeft <= 0) return false;
        if (autoStartSec == 0) secLeft = 0;
        if (secLeft != shownSec) {
            shownSec = secLeft;
            pros::screen::set_pen(0xFFFFFF);
            if (autoStartSec > 0) {
                uiPrint(TEXT_MEDIUM, 5, yPos, "%s in %d s. READY or SKIP?   ", message, secLeft);
            } else {
                uiPrint(TEXT_MEDIUM, 5, yPos, "%s: tap READY or SKIP", message);
            }
            controller.print(1, 0, "A=Ready X=Skip ");
        }

        int x = 0, y = 0;
        bool tap = taps.tapped(x, y);
        if (controller.get_digital_new_press(DIGITAL_X) || (tap && TapReader::inside(SKIP_BUTTON, x, y))) {
            return true;
        }
        if (controller.get_digital_new_press(DIGITAL_A) || (tap && TapReader::inside(btnReady, x, y))) {
            pros::delay(300); // time to take the hand away
            return false;
        }
        pros::delay(20);
    }
}
