#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/push_check.h"

inline void combinedPIDValidation() {
    // --- Open detailed log file ---
    FILE* lf = fopen("/usd/combined_pid_val.csv", "w");
    if (lf) {
        fprintf(lf, "timestamp_ms,event_type,test,step,expected_x,expected_y,expected_h,"
                     "actual_x,actual_y,actual_h,pos_err,ang_err,"
                     "x_err,y_err,move_dist,duration_ms,timed_out,battery_mv,detail\n");
    }
    
    // --- Open individual trajectory log files for each test (easy Desmos graphing) ---
    constexpr int NUM_TESTS = 7;
    FILE* testFiles[NUM_TESTS] = {};  // One file per test
    
    auto openTestTrajectoryFile = [&](int testIdx) {
        char filename[64];
        snprintf(filename, sizeof(filename), "/usd/combined_test%d.txt", testIdx + 1);
        testFiles[testIdx] = fopen(filename, "w");
    };
    
    auto closeTestTrajectoryFile = [&](int testIdx) {
        if (testFiles[testIdx]) {
            fflush(testFiles[testIdx]);
            fclose(testFiles[testIdx]);
            testFiles[testIdx] = nullptr;
        }
    };
    
    auto logEvent = [&](const char* eventType, int test, int step,
                        double ex, double ey, double eh,
                        double ax, double ay, double ah,
                        double posErr, double angErr,
                        double xErr, double yErr, double moveDist,
                        unsigned long durMs, bool timedOut,
                        const char* detail) {
        if (lf) {
            int battMv = pros::battery::get_voltage();
            fprintf(lf, "%lu,%s,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,"
                        "%.4f,%.4f,%.2f,%lu,%d,%d,%s\n",
                    (unsigned long)pros::millis(), eventType, test, step,
                    ex, ey, eh, ax, ay, ah, posErr, angErr,
                    xErr, yErr, moveDist, durMs, timedOut ? 1 : 0,
                    battMv, detail);
            fflush(lf);
        }
    };
    
    // Log trajectory data to test-specific files (only x,y coordinates for Desmos)
    auto logTrajectory = [&](int testIdx, double actualX, double actualY) {
        if (testIdx >= 0 && testIdx < NUM_TESTS && testFiles[testIdx]) {
            fprintf(testFiles[testIdx], "%.2f,%.2f\n", actualX, actualY);
            fflush(testFiles[testIdx]);
        }
    };

    // Session-wide counters
    int totalMoves = 0, totalTurns = 0;
    int moveTimeouts = 0, turnTimeouts = 0;
    double totalMoveDist = 0;

    // ─── INTERACTIVE PID VALUE INPUT ────────────────────────────────
    // Start from the gains in use now (the tuners store their results here).
    // The user can still edit them below.
    double lateralKP = lateral_controller.kP, lateralKD = lateral_controller.kD;
    double angularKP = angular_controller.kP, angularKD = angular_controller.kD;

    // SKIP: drop any edits made on this screen and run with the gains in use now
    auto useCurrentGains = [&]() {
        lateralKP = lateral_controller.kP;
        lateralKD = lateral_controller.kD;
        angularKP = angular_controller.kP;
        angularKD = angular_controller.kD;
    };
    
    // Controller navigation state (outside the main loop)
    int selectedRow = 0, selectedCol = 0;  // Current selection
    uint32_t lastNavTime = 0;
    bool screenDirty = true;  // Dirty flag to minimize redraws
    
    bool pidInputComplete = false;
    while (!pidInputComplete) {
        // Define buttons (outside screenDirty so they're accessible for touchscreen throughout loop)
        UIButton btnLatEdit = {10, 75, 230, 110, 0x44CCFF, "EDIT", "LATERAL"};
        UIButton btnAngEdit = {250, 75, 470, 110, 0xFFCC44, "EDIT", "ANGULAR"};
        UIButton btnConfirm = {10, 120, 230, 155, 0x44CC44, "CONFIRM", "VALUES"};
        UIButton btnCancel = {250, 120, 470, 155, 0xFF4444, "SKIP/USE", "CURRENT GAINS"};
        
        // ─── SCREEN REDRAW (only when state changes) ───
        if (screenDirty) {
            pros::screen::erase();
            pros::screen::set_pen(0xFFFF00);
            uiPrint(TEXT_MEDIUM, 5, 5, "=== PID VALUES INPUT ===");
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_SMALL, 5, 26, "Enter values from tuning sessions:");
            pros::screen::set_pen(0x44CCFF);
            uiPrint(TEXT_SMALL, 5, 41, "Lateral: kP=%.2f  kD=%.2f", lateralKP, lateralKD);
            pros::screen::set_pen(0xFFCC44);
            uiPrint(TEXT_SMALL, 5, 56, "Angular: kP=%.2f  kD=%.2f", angularKP, angularKD);
            
            // Draw all buttons first
            drawButton(btnLatEdit);
            drawButton(btnAngEdit);
            drawButton(btnConfirm);
            drawButton(btnCancel);
            
            // Highlight selected button with a white border
            if (selectedRow == 0 && selectedCol == 0) {
                // Draw thick white border around EDIT LATERAL
                drawButtonHighlight(btnLatEdit);
            } else if (selectedRow == 0 && selectedCol == 1) {
                // Draw thick white border around EDIT ANGULAR
                drawButtonHighlight(btnAngEdit);
            } else if (selectedRow == 1 && selectedCol == 0) {
                // Draw thick white border around CONFIRM
                drawButtonHighlight(btnConfirm);
            } else {  // selectedRow == 1 && selectedCol == 1
                // Draw thick white border around SKIP
                drawButtonHighlight(btnCancel);
            }
            
            pros::screen::set_pen(0xAAAAAA);
            uiPrint(TEXT_SMALL, 5, 165, "U/D/L/R=Navigate | A=Select | X=Skip | B=Back");
            
            screenDirty = false;  // Mark screen as clean
        }
        
        controller.print(0, 0, "Navigate: U/D/L/R");
        controller.print(1, 0, "[%d,%d] A=Select X=Skip B=Back", selectedRow, selectedCol);
        
        uint32_t now = pros::millis();
        
        // Handle controller input
        if (now - lastNavTime > 120) {  // 120ms debounce
            if (controller.get_digital(DIGITAL_UP)) {
                if (selectedRow != 0) {
                    selectedRow = 0;
                    screenDirty = true;
                }
                lastNavTime = now;
            } else if (controller.get_digital(DIGITAL_DOWN)) {
                if (selectedRow != 1) {
                    selectedRow = 1;
                    screenDirty = true;
                }
                lastNavTime = now;
            } else if (controller.get_digital(DIGITAL_LEFT)) {
                if (selectedCol != 0) {
                    selectedCol = 0;
                    screenDirty = true;
                }
                lastNavTime = now;
            } else if (controller.get_digital(DIGITAL_RIGHT)) {
                if (selectedCol != 1) {
                    selectedCol = 1;
                    screenDirty = true;
                }
                lastNavTime = now;
            }
        }
        
        // Handle button A (select)
        if (controller.get_digital_new_press(DIGITAL_A)) {
            if (selectedRow == 0 && selectedCol == 0) {
                // Edit Lateral kP
                if (inputDecimal("Lateral kP", 0.3, 15.0, lateralKP)) {
                    // Edit Lateral kD
                    inputDecimal("Lateral kD", 0.0, 60.0, lateralKD);
                }
                screenDirty = true;  // Redraw menu after returning from inputDecimal
            } else if (selectedRow == 0 && selectedCol == 1) {
                // Edit Angular kP
                if (inputDecimal("Angular kP", 0.5, 20.0, angularKP)) {
                    // Edit Angular kD
                    inputDecimal("Angular kD", 2.0, 80.0, angularKD);
                }
                screenDirty = true;  // Redraw menu after returning from inputDecimal
            } else if (selectedRow == 1 && selectedCol == 0) {
                // Confirm and start tests
                pidInputComplete = true;
                drainTouch();
            } else if (selectedRow == 1 && selectedCol == 1) {
                // Use the current gains and start tests
                useCurrentGains();
                pidInputComplete = true;
                drainTouch();
            }
        }
        
        // Handle button X (skip)
        if (controller.get_digital_new_press(DIGITAL_X)) {
            useCurrentGains();
            pidInputComplete = true;
            drainTouch();
        }
        
        // Handle button B (go back)
        if (controller.get_digital_new_press(DIGITAL_B)) {
            // Leave without running any tests or changing any gains
            if (lf) fclose(lf);
            drainTouch();
            return;
        }
        
        // Handle touchscreen
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        if (t.touch_status == pros::E_TOUCH_PRESSED) {
            if (t.x >= btnLatEdit.x0 && t.x <= btnLatEdit.x1 && t.y >= btnLatEdit.y0 && t.y <= btnLatEdit.y1) {
                selectedRow = 0;
                selectedCol = 0;
                // Edit Lateral kP
                if (inputDecimal("Lateral kP", 0.3, 15.0, lateralKP)) {
                    // Edit Lateral kD
                    inputDecimal("Lateral kD", 0.0, 60.0, lateralKD);
                }
                screenDirty = true;  // Redraw after returning from inputDecimal
            } else if (t.x >= btnAngEdit.x0 && t.x <= btnAngEdit.x1 && t.y >= btnAngEdit.y0 && t.y <= btnAngEdit.y1) {
                selectedRow = 0;
                selectedCol = 1;
                // Edit Angular kP
                if (inputDecimal("Angular kP", 0.5, 20.0, angularKP)) {
                    // Edit Angular kD
                    inputDecimal("Angular kD", 2.0, 80.0, angularKD);
                }
                screenDirty = true;  // Redraw after returning from inputDecimal
            } else if (t.x >= btnConfirm.x0 && t.x <= btnConfirm.x1 && t.y >= btnConfirm.y0 && t.y <= btnConfirm.y1) {
                selectedRow = 1;
                selectedCol = 0;
                // Confirm and start tests
                pidInputComplete = true;
                drainTouch();
            } else if (t.x >= btnCancel.x0 && t.x <= btnCancel.x1 && t.y >= btnCancel.y0 && t.y <= btnCancel.y1) {
                selectedRow = 1;
                selectedCol = 1;
                // Use the current gains and start tests
                useCurrentGains();
                pidInputComplete = true;
                drainTouch();
            }
        }
        
        pros::delay(30);  // Small delay for responsiveness
    }

    // Apply user-input or default PID values to the LIVE chassis controllers
    setPIDGains(chassis.lateralPID, lateral_controller, lateralKP, 0, lateralKD);
    setPIDGains(chassis.angularPID, angular_controller, angularKP, 0, angularKD);
    
    // Also update the settings structures for reference/display
    lateral_controller.kP = lateralKP;
    lateral_controller.kD = lateralKD;
    angular_controller.kP = angularKP;
    angular_controller.kD = angularKD;




    // Helper: compute position error from expected
    auto posError = [](double ax, double ay, double ex, double ey) -> double {
        return std::sqrt((ax - ex) * (ax - ex) + (ay - ey) * (ay - ey));
    };
    // Helper: compute angular error (wrapped to ±180)
    auto angError = [](double actual, double expected) -> double {
        double err = actual - expected;
        while (err > 180) err -= 360;
        while (err < -180) err += 360;
        return std::fabs(err);
    };

    // Move timeout helper based on distance (generous for PD settle)
    auto getMoveTimeout = [](float dist) -> int {
        if (dist > 96) return 12000;
        if (dist > 48) return 9000;
        if (dist > 36) return 7000;
        return 5000;
    };
    constexpr int TURN_TIMEOUT  = 5000;  // primary turn attempt
    constexpr int TURN_RETRY_MS = 2000;  // each correction retry
    constexpr int TURN_MAX_RETRIES = 3;  // max correction attempts
    constexpr float TURN_OK_DEG = 1.5f;  // acceptable angular error
    constexpr int LOW_BATTERY_MV = 12500; // warn below this

    // Test descriptions with per-test placement info
    struct SubTest {
        const char* name;      // Short title for brain header
        const char* ctrlName;  // Short title for controller (max ~19 chars)
        const char* desc;      // Description of what robot does
        const char* space;     // Space required (shown to operator)
        const char* place;     // Placement instruction (shown to operator)
    };
    SubTest tests[7] = {
        {"24\" Fwd+Right 24\"",  "24 Fwd+Rt 24",
         "Move 24\" fwd, turn right 90, move 24\"",
         "24\" ahead + 24\" to the RIGHT",
         "Face STRAIGHT, clear 24\" ahead & 24\" right"},
        {"24\" Fwd+Left 24\"",   "24 Fwd+Lt 24",
         "Move 24\" fwd, turn left 90, move 24\"",
         "24\" ahead + 24\" to the LEFT",
         "Face STRAIGHT, clear 24\" ahead & 24\" left"},
        {"24\" Square CW",       "24 Sq CW",
         "24\" square clockwise (4 sides, returns to start)",
         "24\" ahead + 24\" to the RIGHT",
         "Face STRAIGHT, clear 24\"x24\" area to front-right"},
        {"24\" Square CCW",      "24 Sq CCW",
         "24\" square counter-clockwise (4 sides, returns to start)",
         "24\" ahead + 24\" to the LEFT",
         "Face STRAIGHT, clear 24\"x24\" area to front-left"},
        {"48\" Fwd+Right 48\"",  "48 Fwd+Rt 48",
         "Move 48\" fwd, turn right 90, move 48\"",
         "48\" ahead + 48\" to the RIGHT",
         "Face STRAIGHT, clear 48\" ahead & 48\" right"},
        {"48\" Fwd+Left 48\"",   "48 Fwd+Lt 48",
         "Move 48\" fwd, turn left 90, move 48\"",
         "48\" ahead + 48\" to the LEFT",
         "Face STRAIGHT, clear 48\" ahead & 48\" left"},
        {"120x48 Rect CW",       "120x48 Rect CW",
         "Rectangle 120x48 CW (4 sides, returns to start)",
         "120\" ahead + 48\" to the RIGHT",
         "Face STRAIGHT, clear 120\"x48\" area to front-right"},
    };

    // Per-test results
    double testPosErr[NUM_TESTS] = {};
    double testAngErr[NUM_TESTS] = {};
    double testMaxStepPosErr[NUM_TESTS] = {};
    bool testCompleted[NUM_TESTS] = {};

    {
        int battMv = pros::battery::get_voltage();
        int battPct = pros::battery::get_capacity();
        double maxMotorTemp = std::max({L1.get_temperature(), L2.get_temperature(), L3.get_temperature(),
                                        R1.get_temperature(), R2.get_temperature(), R3.get_temperature()});
        char startDetail[128];
        snprintf(startDetail, sizeof(startDetail),
                 "Ang kP=%.2f kD=%.2f | Lat kP=%.2f kD=%.2f | Batt=%dmV %d%% | MotorTemp=%.1f°C",
                 angular_controller.kP, angular_controller.kD,
                 lateral_controller.kP, lateral_controller.kD,
                 battMv, battPct, maxMotorTemp);
        logEvent("SESSION_START", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                 0, 0, 0, 0, false, startDetail);
    }

    // ─── INITIAL INSTRUCTIONS ───────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== COMBINED PID VALIDATION ===");
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 28, "Validates angular + lateral PID working together.");
    uiPrint(TEXT_SMALL, 5, 43, "  1. Robot runs 7 combo tests (moves + turns)");
    uiPrint(TEXT_SMALL, 5, 58, "  2. 30 s gap between tests for repositioning");
    uiPrint(TEXT_SMALL, 5, 73, "  3. Each test needs DIFFERENT placement & space");
    uiPrint(TEXT_SMALL, 5, 88, "  4. Screen shows WHERE to place & space needed");
    uiPrint(TEXT_SMALL, 5, 103, "  5. Hands OFF while it moves! SKIP (or X) stops it");
    pros::screen::set_pen(0xFFFF00);
    uiPrint(TEXT_SMALL, 5, 118, "  Using YOUR PID values from tuning:");
    pros::screen::set_pen(0x44CCFF);
    uiPrint(TEXT_SMALL, 5, 133, "  Lat kP=%.2f kD=%.2f  |  Ang kP=%.2f kD=%.2f",
        lateral_controller.kP, lateral_controller.kD, angular_controller.kP, angular_controller.kD);
    pros::screen::set_pen(0xFF8800);
    uiPrint(TEXT_SMALL, 5, 148, "  FIRST: %s", tests[0].space);
    uiPrint(TEXT_SMALL, 5, 163, "  %s", tests[0].place);
    controller.print(0, 0, "Combined PID Val");

    bool skipNext = waitReadyOrSkip(178, "Start", 30);

    // Shows where to put the robot for test `next`, then READY or SKIP.
    // Returns true for SKIP. After a hand push somebody is holding the robot,
    // so it never starts by itself then.
    auto promptNextTest = [&](int next, bool afterPush) -> bool {
        pros::screen::erase();
        pros::screen::set_pen(0x44CC44);
        if (afterPush) {
            uiPrint(TEXT_MEDIUM, 5, 5, "Test %d SKIPPED", next);
        } else {
            uiPrint(TEXT_MEDIUM, 5, 5,
                "Test %d DONE | pe=%.1f\" ae=%.1f", next, testPosErr[next - 1], testAngErr[next - 1]);
        }

        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 30,
            "NEXT: Test %d/%d - %s", next + 1, NUM_TESTS, tests[next].name);
        uiPrint(TEXT_SMALL, 5, 52, "%s", tests[next].desc);

        pros::screen::set_pen(0xFF8800);
        uiPrint(TEXT_SMALL, 5, 70, "PLACEMENT:");
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 85, "  Space: %s", tests[next].space);
        uiPrint(TEXT_SMALL, 5, 100, "  %s", tests[next].place);

        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_SMALL, 5, 120, "Pick up robot, place at NEW position,");
        uiPrint(TEXT_SMALL, 5, 135, "point STRAIGHT, set down, tap READY.");

        controller.print(0, 0, "Next:%s", tests[next].ctrlName);
        return waitReadyOrSkip(178, "Next test", afterPush ? 0 : 30);
    };

    // SKIP: the test stays out of the results; check the odom pod by hand instead.
    auto skipTest = [&](int t, const char* when) {
        logEvent("TEST_SKIPPED", t + 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                 0, 0, 0, 0, false, when);
        handPushCheck();
    };

    // ─── RUN 7 SUB-TESTS ────────────────────────────────────────────
    for (int t = 0; t < NUM_TESTS; t++) {
        const bool lastTest = (t == NUM_TESTS - 1);
        if (skipNext) {
            skipTest(t, "skipped before the test");
            skipNext = !lastTest && promptNextTest(t + 1, true);
            continue;
        }

        // Show test info
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5,
            "Test %d/%d: %s", t + 1, NUM_TESTS, tests[t].name);
        uiPrint(TEXT_SMALL, 5, 26, "%s", tests[t].desc);
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 41, "Space: %s", tests[t].space);
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 56, "Running...");
        controller.print(0, 0, "T%d/%d %s", t + 1, NUM_TESTS, tests[t].ctrlName);
        controller.print(1, 0, "X=Skip         ");

        // Reset pose at start of each test
        chassis.setPose(0, 0, 0);
        pros::delay(300);
        
        // Open trajectory file for this test
        openTestTrajectoryFile(t);

        {
            int battMv = pros::battery::get_voltage();
            int battPct = pros::battery::get_capacity();
            char startDetail[128];
            snprintf(startDetail, sizeof(startDetail), "%s | Batt=%dmV %d%%",
                     tests[t].name, battMv, battPct);
            logEvent("TEST_START", t + 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                     0, 0, 0, 0, false, startDetail);

            // Warn if battery is low — results will be degraded
            if (battMv < LOW_BATTERY_MV) {
                pros::screen::set_pen(0xFF4444);
                uiPrint(TEXT_SMALL, 5, 56,
                    "LOW BATTERY %dmV - results may be inaccurate!", battMv);
                controller.print(1, 0, "LOW BATT %dmV!", battMv);
                char warnDetail[80];
                snprintf(warnDetail, sizeof(warnDetail),
                         "LOW_BATTERY: %dmV %d%% at test %d start", battMv, battPct, t + 1);
                logEvent("WARNING", t + 1, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                         0, 0, 0, 0, false, warnDetail);
                pros::delay(2000);
            }
        }

        double maxStepErr = 0;
        int stepNum = 0;
        SkipWatcher skipButton; // once tapped, the remaining steps do nothing

        // Lambda: execute a move, log position, track error
        auto doMove = [&](float targetX, float targetY, float expX, float expY, float expH,
                          bool forwards, const char* moveDesc) {
            if (skipButton.pressed()) return;
            stepNum++;
            totalMoves++;
            lemlib::MoveToPointParams params;
            params.forwards = forwards;
            params.maxSpeed = 127;
            // Estimate distance from current position
            lemlib::Pose cur = chassis.getPose();
            float moveDist = std::sqrt((targetX - cur.x) * (targetX - cur.x) +
                                       (targetY - cur.y) * (targetY - cur.y));
            totalMoveDist += moveDist;
            int timeout = getMoveTimeout(moveDist);
            uint32_t t0 = pros::millis();
            chassis.moveToPoint(targetX, targetY, timeout, params, true); // async so SKIP can stop it
            if (skipButton.waitMotion()) return;
            uint32_t t1 = pros::millis();
            if (skipButton.wait(500)) return;
            lemlib::Pose p = chassis.getPose();
            double pe = posError(p.x, p.y, expX, expY);
            double ae = angError(p.theta, expH);
            double xErr = p.x - expX;  // signed: + means too far right
            double yErr = p.y - expY;  // signed: + means too far forward
            bool timedOut = (t1 - t0) >= (uint32_t)timeout;
            if (timedOut) moveTimeouts++;
            if (pe > maxStepErr) maxStepErr = pe;
            unsigned long durMs = (unsigned long)(t1 - t0);
            double speed = (durMs > 0) ? (moveDist / (durMs / 1000.0)) : 0;

            char detail[128];
            snprintf(detail, sizeof(detail),
                     "%s %s %lums pos=(%.1f;%.1f) h=%.1f xE=%.2f yE=%.2f spd=%.1f\"/s",
                     moveDesc, timedOut ? "TIMEOUT" : "SETTLED",
                     durMs, p.x, p.y, p.theta, xErr, yErr, speed);
            logEvent("MOVE", t + 1, stepNum, expX, expY, expH,
                     p.x, p.y, p.theta, pe, ae,
                     xErr, yErr, moveDist, durMs, timedOut, detail);
            logTrajectory(t, p.x, p.y);

            pros::screen::set_pen(pe < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            uiPrint(TEXT_SMALL, 5, 56 + stepNum * 15,
                "  %s -> (%.1f,%.1f) h=%.1f pe=%.1f\" ae=%.1f",
                moveDesc, p.x, p.y, p.theta, pe, ae);
        };

        auto doTurn = [&](float heading, float expH, const char* turnDesc) {
            if (skipButton.pressed()) return;
            stepNum++;
            totalTurns++;
            // Capture position BEFORE turn to measure drift
            lemlib::Pose before = chassis.getPose();
            uint32_t t0 = pros::millis();
            chassis.turnToHeading(heading, TURN_TIMEOUT, {}, true);
            if (skipButton.waitMotion()) return;
            uint32_t t1 = pros::millis();
            if (skipButton.wait(300)) return;
            lemlib::Pose p = chassis.getPose();
            double ae = angError(p.theta, expH);
            bool timedOut = (t1 - t0) >= (uint32_t)TURN_TIMEOUT;
            if (timedOut) turnTimeouts++;
            unsigned long durMs = (unsigned long)(t1 - t0);

            // Correction retries if angular error too large
            int retries = 0;
            while (ae > TURN_OK_DEG && retries < TURN_MAX_RETRIES) {
                retries++;
                uint32_t rt0 = pros::millis();
                chassis.turnToHeading(heading, TURN_RETRY_MS, {}, true);
                if (skipButton.waitMotion()) return;
                uint32_t rt1 = pros::millis();
                if (skipButton.wait(200)) return;
                lemlib::Pose rp = chassis.getPose();
                double newAe = angError(rp.theta, expH);
                bool rTimedOut = (rt1 - rt0) >= (uint32_t)TURN_RETRY_MS;
                durMs += (unsigned long)(rt1 - rt0) + 200;

                char retryDetail[128];
                snprintf(retryDetail, sizeof(retryDetail),
                         "%s RETRY#%d %s %lums h=%.1f ae=%.2f->%.2f",
                         turnDesc, retries, rTimedOut ? "TIMEOUT" : "SETTLED",
                         (unsigned long)(rt1 - rt0), rp.theta, ae, newAe);
                logEvent("TURN_RETRY", t + 1, stepNum, rp.x, rp.y, expH,
                         rp.x, rp.y, rp.theta, 0, newAe,
                         0, 0, 0, (unsigned long)(rt1 - rt0), rTimedOut, retryDetail);
                ae = newAe;
                p = rp;
            }

            // Position drift during the full turn sequence
            double turnDriftX = p.x - before.x;
            double turnDriftY = p.y - before.y;
            double turnDrift = std::sqrt(turnDriftX * turnDriftX + turnDriftY * turnDriftY);

            char detail[128];
            snprintf(detail, sizeof(detail),
                     "%s %s %lums h=%.1f ae=%.2f drift=%.2f(dx=%.2f;dy=%.2f) r=%d",
                     turnDesc, timedOut ? "TIMEOUT" : "SETTLED",
                     durMs, p.theta, ae, turnDrift, turnDriftX, turnDriftY, retries);
            logEvent("TURN", t + 1, stepNum, before.x, before.y, expH,
                     p.x, p.y, p.theta, turnDrift, ae,
                     turnDriftX, turnDriftY, 0, durMs, timedOut, detail);
            logTrajectory(t, p.x, p.y);

            pros::screen::set_pen(ae < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            uiPrint(TEXT_SMALL, 5, 56 + stepNum * 15,
                "  %s -> h=%.1f ae=%.1f drft=%.1f r=%d",
                turnDesc, p.theta, ae, turnDrift, retries);
        };

        // Execute the test steps
        // Note: heading 0=forward(+Y), 90=right(+X), 270(-90)=left(-X)
        // moveToPoint uses field coordinates: X=right, Y=forward
        switch (t) {
            case 0: // 24" fwd + right turn + 24" fwd
                doMove(0, 24, 0, 24, 0, true, "Fwd 24\"");
                doTurn(90, 90, "Turn right 90");
                doMove(24, 24, 24, 24, 90, true, "Fwd 24\"");
                break;

            case 1: // 24" fwd + left turn + 24" fwd
                doMove(0, 24, 0, 24, 0, true, "Fwd 24\"");
                doTurn(270, 270, "Turn left 90");
                doMove(-24, 24, -24, 24, 270, true, "Fwd 24\"");
                break;

            case 2: // 24" square clockwise (start heading 0)
                // Side 1: forward +Y
                doMove(0, 24, 0, 24, 0, true, "CW side1 24\"");
                doTurn(90, 90, "CW turn1 right");
                // Side 2: forward +X
                doMove(24, 24, 24, 24, 90, true, "CW side2 24\"");
                doTurn(180, 180, "CW turn2 right");
                // Side 3: forward -Y
                doMove(24, 0, 24, 0, 180, true, "CW side3 24\"");
                doTurn(270, 270, "CW turn3 right");
                // Side 4: forward -X back to origin
                doMove(0, 0, 0, 0, 270, true, "CW side4 24\"");
                doTurn(0, 0, "CW turn4 right");
                break;

            case 3: // 24" square counter-clockwise
                // Side 1: forward +Y
                doMove(0, 24, 0, 24, 0, true, "CCW side1 24\"");
                doTurn(270, 270, "CCW turn1 left");
                // Side 2: forward -X
                doMove(-24, 24, -24, 24, 270, true, "CCW side2 24\"");
                doTurn(180, 180, "CCW turn2 left");
                // Side 3: forward -Y
                doMove(-24, 0, -24, 0, 180, true, "CCW side3 24\"");
                doTurn(90, 90, "CCW turn3 left");
                // Side 4: forward +X back to origin
                doMove(0, 0, 0, 0, 90, true, "CCW side4 24\"");
                doTurn(0, 0, "CCW turn4 left");
                break;

            case 4: // 48" fwd + right turn + 48" fwd
                doMove(0, 48, 0, 48, 0, true, "Fwd 48\"");
                doTurn(90, 90, "Turn right 90");
                doMove(48, 48, 48, 48, 90, true, "Fwd 48\"");
                break;

            case 5: // 48" fwd + left turn + 48" fwd
                doMove(0, 48, 0, 48, 0, true, "Fwd 48\"");
                doTurn(270, 270, "Turn left 90");
                doMove(-48, 48, -48, 48, 270, true, "Fwd 48\"");
                break;

            case 6: // 120x48 rectangle clockwise
                // Side 1: 120" forward (+Y)
                doMove(0, 120, 0, 120, 0, true, "Rect side1 120\"");
                doTurn(90, 90, "Rect turn1 right");
                // Side 2: 48" forward (+X)
                doMove(48, 120, 48, 120, 90, true, "Rect side2 48\"");
                doTurn(180, 180, "Rect turn2 right");
                // Side 3: 120" forward (-Y)
                doMove(48, 0, 48, 0, 180, true, "Rect side3 120\"");
                doTurn(270, 270, "Rect turn3 right");
                // Side 4: 48" forward (-X) back to origin
                doMove(0, 0, 0, 0, 270, true, "Rect side4 48\"");
                doTurn(0, 0, "Rect turn4 right");
                break;
        }

        if (skipButton.pressed()) {
            closeTestTrajectoryFile(t);
            skipTest(t, "stopped during the test");
            skipNext = !lastTest && promptNextTest(t + 1, true);
            continue;
        }

        // The robot has stopped, so take SKIP away; the RESULT line needs the space
        pros::screen::set_pen(0x000000);
        pros::screen::fill_rect(SKIP_BUTTON.x0 - 5, SKIP_BUTTON.y0 - 5, SKIP_BUTTON.x1 + 5, SKIP_BUTTON.y1 + 4);

        // Get final position for this test
        pros::delay(500);
        lemlib::Pose finalP = chassis.getPose();

        // For closed-loop tests (squares/rect), expected final is (0,0,0)
        // For L-shaped tests, expected final varies
        double expFinalX = 0, expFinalY = 0, expFinalH = 0;
        switch (t) {
            case 0: expFinalX = 24; expFinalY = 24; expFinalH = 90; break;
            case 1: expFinalX = -24; expFinalY = 24; expFinalH = 270; break;
            case 2: expFinalX = 0; expFinalY = 0; expFinalH = 0; break;  // square CW
            case 3: expFinalX = 0; expFinalY = 0; expFinalH = 0; break;  // square CCW
            case 4: expFinalX = 48; expFinalY = 48; expFinalH = 90; break;
            case 5: expFinalX = -48; expFinalY = 48; expFinalH = 270; break;
            case 6: expFinalX = 0; expFinalY = 0; expFinalH = 0; break;  // rectangle
        }

        double finalPE = posError(finalP.x, finalP.y, expFinalX, expFinalY);
        double finalAE = angError(finalP.theta, expFinalH);
        testPosErr[t] = finalPE;
        testAngErr[t] = finalAE;
        testMaxStepPosErr[t] = maxStepErr;
        testCompleted[t] = true;

        double finalXE = finalP.x - expFinalX;
        double finalYE = finalP.y - expFinalY;

        char summary[160];
        snprintf(summary, sizeof(summary),
                 "Final (%.1f;%.1f;%.1f) exp (%.0f;%.0f;%.0f) pe=%.2f ae=%.2f xE=%.2f yE=%.2f maxStep=%.2f",
                 finalP.x, finalP.y, finalP.theta,
                 expFinalX, expFinalY, expFinalH,
                 finalPE, finalAE, finalXE, finalYE, maxStepErr);
        logEvent("TEST_END", t + 1, stepNum, expFinalX, expFinalY, expFinalH,
                 finalP.x, finalP.y, finalP.theta, finalPE, finalAE,
                 finalXE, finalYE, 0, 0, false, summary);

        // Show test result
        int resultY = 60 + (stepNum + 1) * 15;
        pros::screen::set_pen(finalPE < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        uiPrint(TEXT_SMALL, 5, resultY,
            "RESULT: pos=(%.1f,%.1f) h=%.1f | pe=%.1f\" ae=%.1f",
            finalP.x, finalP.y, finalP.theta, finalPE, finalAE);

        controller.print(0, 0, "T%d pe=%.1f ae=%.1f", t + 1, finalPE, finalAE);

        closeTestTrajectoryFile(t);
        if (!lastTest) skipNext = promptNextTest(t + 1, false);
    }

    // ─── SESSION SUMMARY & INSIGHTS ─────────────────────────────────
    double totalPosErr = 0, totalAngErr = 0;
    double maxPosErr = 0, maxAngErr = 0;
    int worstPosTest = 0, worstAngTest = 0;
    int completedCount = 0;

    for (int i = 0; i < NUM_TESTS; i++) {
        if (!testCompleted[i]) continue;
        completedCount++;
        totalPosErr += testPosErr[i];
        totalAngErr += testAngErr[i];
        if (testPosErr[i] > maxPosErr) { maxPosErr = testPosErr[i]; worstPosTest = i; }
        if (testAngErr[i] > maxAngErr) { maxAngErr = testAngErr[i]; worstAngTest = i; }
    }
    double avgPosErr = completedCount > 0 ? totalPosErr / completedCount : 0;
    double avgAngErr = completedCount > 0 ? totalAngErr / completedCount : 0;

    // Separate closed-loop (squares/rect return to origin) from open-loop (L-shapes)
    double closedPosErr = 0;
    int closedCount = 0;
    double openPosErr = 0;
    int openCount = 0;
    for (int i = 0; i < NUM_TESTS; i++) {
        if (!testCompleted[i]) continue;
        if (i == 2 || i == 3 || i == 6) { // squares + rectangle
            closedPosErr += testPosErr[i];
            closedCount++;
        } else {
            openPosErr += testPosErr[i];
            openCount++;
        }
    }
    double avgClosedErr = closedCount > 0 ? closedPosErr / closedCount : 0;
    double avgOpenErr = openCount > 0 ? openPosErr / openCount : 0;

    char sumDetail[160];
    snprintf(sumDetail, sizeof(sumDetail),
             "Completed %d/%d | avgPE=%.2f maxPE=%.2f | avgAE=%.2f maxAE=%.2f | "
             "moves=%d(TO=%d) turns=%d(TO=%d) dist=%.0f",
             completedCount, NUM_TESTS, avgPosErr, maxPosErr, avgAngErr, maxAngErr,
             totalMoves, moveTimeouts, totalTurns, turnTimeouts, totalMoveDist);
    logEvent("SESSION_SUMMARY", 0, 0, avgPosErr, maxPosErr, avgAngErr,
             avgClosedErr, avgOpenErr, 0, 0, 0,
             0, 0, totalMoveDist, 0, false, sumDetail);

    // Log per-test results
    for (int i = 0; i < NUM_TESTS; i++) {
        if (!testCompleted[i]) continue;
        char resultDetail[128];
        bool isClosed = (i == 2 || i == 3 || i == 6);
        snprintf(resultDetail, sizeof(resultDetail),
                 "%s | pe=%.2f ae=%.2f maxStep=%.2f %s",
                 tests[i].name, testPosErr[i], testAngErr[i], testMaxStepPosErr[i],
                 isClosed ? "CLOSED_LOOP" : "OPEN_LOOP");
        logEvent("TEST_RESULT", i + 1, 0, testPosErr[i], testAngErr[i], testMaxStepPosErr[i],
                 0, 0, 0, 0, 0,
                 0, 0, 0, 0, false, resultDetail);
    }

    // Generate insights
    auto logInsight = [&](const char* msg) {
        logEvent("INSIGHT", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                 0, 0, 0, 0, false, msg);
    };

    // Overall quality
    if (completedCount == 0) {
        logInsight("NO_DATA: Every test was skipped, so nothing was validated.");
    } else if (avgPosErr < 2.0 && avgAngErr < 3.0) {
        logInsight("GOOD: Combined PID values working well. Avg pos err < 2 in; ang err < 3 deg.");
    }
    if (avgPosErr >= 2.0) {
        logInsight("HIGH_POS_ERROR: Avg pos err >= 2 in. Lateral kP may need increase or check wheel slip.");
    }
    if (avgAngErr >= 3.0) {
        logInsight("HIGH_ANG_ERROR: Avg angular err >= 3 deg. Angular PID needs re-tuning.");
    }
    if (closedCount > 0 && avgClosedErr > 3.0) {
        logInsight("CLOSED_LOOP_DRIFT: Squares/rect not returning to origin. Errors accumulate over turns.");
    }

    // Timeout analysis
    if (moveTimeouts > 0 || turnTimeouts > 0) {
        char toInsight[100];
        snprintf(toInsight, sizeof(toInsight),
                 "TIMEOUTS: %d/%d moves and %d/%d turns timed out."
                 " Increase timeouts or reduce kD for faster settle.",
                 moveTimeouts, totalMoves, turnTimeouts, totalTurns);
        logInsight(toInsight);
    }
    if (moveTimeouts == 0 && turnTimeouts == 0 && completedCount == NUM_TESTS) {
        logInsight("NO_TIMEOUTS: All moves and turns settled within timeout. Good.");
    }

    // Distance-dependent: 24" vs 48" L-shapes
    if (completedCount >= 4) {
        double avg24 = 0, avg48 = 0;
        int n24 = 0, n48 = 0;
        if (testCompleted[0]) { avg24 += testPosErr[0]; n24++; }
        if (testCompleted[1]) { avg24 += testPosErr[1]; n24++; }
        if (testCompleted[4]) { avg48 += testPosErr[4]; n48++; }
        if (testCompleted[5]) { avg48 += testPosErr[5]; n48++; }
        if (n24 > 0 && n48 > 0) {
            avg24 /= n24; avg48 /= n48;
            if (avg48 > avg24 * 1.5) {
                char distInsight[100];
                snprintf(distInsight, sizeof(distInsight),
                         "DISTANCE_DEPENDENT: 48 in tests (%.1f in) worse than 24 in (%.1f in)"
                         " - momentum/overshoot issue. Consider limiting maxSpeed for long moves.",
                         avg48, avg24);
                logInsight(distInsight);
            }
        }
    }

    // Right turn vs Left turn bias (L-shape tests)
    if (testCompleted[0] && testCompleted[1]) {
        double rtErr = testPosErr[0], ltErr = testPosErr[1];
        if (std::fabs(rtErr - ltErr) > 1.5) {
            char turnBias[100];
            snprintf(turnBias, sizeof(turnBias),
                     "TURN_BIAS_24: Right-L=%.1f in vs Left-L=%.1f in. %s turns have more error.",
                     rtErr, ltErr, rtErr > ltErr ? "Right" : "Left");
            logInsight(turnBias);
        }
    }
    if (testCompleted[4] && testCompleted[5]) {
        double rtErr = testPosErr[4], ltErr = testPosErr[5];
        if (std::fabs(rtErr - ltErr) > 1.5) {
            char turnBias[100];
            snprintf(turnBias, sizeof(turnBias),
                     "TURN_BIAS_48: Right-L=%.1f in vs Left-L=%.1f in. %s turns have more error.",
                     rtErr, ltErr, rtErr > ltErr ? "Right" : "Left");
            logInsight(turnBias);
        }
    }

    // CW vs CCW comparison
    if (testCompleted[2] && testCompleted[3]) {
        double cwErr = testPosErr[2], ccwErr = testPosErr[3];
        char cwccw[100];
        snprintf(cwccw, sizeof(cwccw),
                 "CW_VS_CCW: CW square pe=%.1f in; CCW square pe=%.1f in.%s",
                 cwErr, ccwErr,
                 std::fabs(cwErr - ccwErr) > 2.0 ? " SIGNIFICANT BIAS - mechanical asymmetry?" : " Similar.");
        logInsight(cwccw);
    }

    // Rectangle 120" side analysis
    if (testCompleted[6]) {
        char rectInsight[100];
        snprintf(rectInsight, sizeof(rectInsight),
                 "RECTANGLE: 120x48 CW pe=%.1f in ae=%.1f deg maxStep=%.1f in. "
                 "Tests long-distance + turn accumulation.",
                 testPosErr[6], testAngErr[6], testMaxStepPosErr[6]);
        logInsight(rectInsight);
    }

    // Battery health check
    {
        int endBatt = pros::battery::get_voltage();
        int endPct = pros::battery::get_capacity();
        double endMaxMotorTemp = std::max({L1.get_temperature(), L2.get_temperature(), L3.get_temperature(),
                                           R1.get_temperature(), R2.get_temperature(), R3.get_temperature()});
        char battInsight[200];
        snprintf(battInsight, sizeof(battInsight),
                 "BATTERY_END: %dmV %d%% | MotorTemp=%.1f°C. If batt < 12000mV results may be degraded.",
                 endBatt, endPct, endMaxMotorTemp);
        logInsight(battInsight);
    }

    logEvent("SESSION_END", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             0, 0, 0, 0, false, "Combined PID validation complete");

    if (lf) { fflush(lf); fclose(lf); }

    // ─── FINAL SUMMARY SCREEN ───────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== COMBINED PID VALIDATION DONE ===");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::set_pen(0x44CCFF);
    uiPrint(TEXT_SMALL, 5, 28, "Lat kP=%.2f kD=%.2f  |  Ang kP=%.2f kD=%.2f",
        lateral_controller.kP, lateral_controller.kD, angular_controller.kP, angular_controller.kD);
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 43, "Tests: %d/%d completed", completedCount, NUM_TESTS);

    if (completedCount == 0) {
        pros::screen::set_pen(0xFF8800);
        uiPrint(TEXT_SMALL, 5, 68, "Every test was skipped, so nothing was validated.");
    } else {
        pros::screen::set_pen(avgPosErr < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        uiPrint(TEXT_SMALL, 5, 58,
            "Avg pos err: %.1f\"  Max: %.1f\" (%s)",
            avgPosErr, maxPosErr, tests[worstPosTest].name);
        pros::screen::set_pen(avgAngErr < 3.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        uiPrint(TEXT_SMALL, 5, 73,
            "Avg ang err: %.1f deg  Max: %.1f deg (%s)",
            avgAngErr, maxAngErr, tests[worstAngTest].name);
    }

    if (closedCount > 0) {
        pros::screen::set_pen(avgClosedErr < 3.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        uiPrint(TEXT_SMALL, 5, 88,
            "Closed-loop (squares/rect) avg err: %.1f\"", avgClosedErr);
    }
    if (openCount > 0) {
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_SMALL, 5, 103,
            "Open-loop (L-shapes) avg err: %.1f\"", avgOpenErr);
    }

    // Per-test summary
    pros::screen::set_pen(0xAAAAAA);
    for (int i = 0; i < NUM_TESTS && i < 7; i++) {
        if (!testCompleted[i]) continue;
        uiPrint(TEXT_SMALL, 5, 118 + i * 15,
            "T%d %s: pos=%.1f\" ang=%.1f",
            i + 1, tests[i].name, testPosErr[i], testAngErr[i]);
    }

    if (completedCount == 0) controller.print(0, 0, "All skipped    ");
    else controller.print(0, 0, "PE:%.1f AE:%.1f", avgPosErr, avgAngErr);
    controller.print(1, 0, "See brain + logs");

    // Wait for user to read, then return
    pros::delay(5000);
}
