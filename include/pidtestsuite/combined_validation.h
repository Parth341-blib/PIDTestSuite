#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/push_check.h"

// Draws the path a test drives, seen from above, with forward pointing up. The dot is where
// the robot starts. legDone[i] is 1 for a leg that ended on target, 0 for one that did not
// and -1 for one still to come; `current` is the leg being driven (-1 for none).
inline void uiPath(const float corners[][2], int legs, const int* legDone, int current) {
    constexpr int X = 20, Y = 48, W = 190, H = 118, HALF = 4;
    float left = 0, right = 0, top = 0;
    for (int i = 0; i <= legs; i++) {
        left = std::min(left, corners[i][0]);
        right = std::max(right, corners[i][0]);
        top = std::max(top, corners[i][1]);
    }
    const float scale = std::min(W / (right - left), H / top);
    const int startX = X + (int)((W - (right - left) * scale) / 2 - left * scale);
    auto px = [&](int i) { return startX + (int)(corners[i][0] * scale); };
    auto py = [&](int i) { return Y + H - (int)(corners[i][1] * scale); };

    // Legs still to come first, so that finished ones are drawn over the shared corners
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < legs; i++) {
            bool plain = legDone[i] < 0 && i != current;
            if (plain != (pass == 0)) continue;
            uint32_t color = i == current ? UI_WHITE : plain ? 0x4A5666 : legDone[i] ? UI_GREEN : UI_RED;
            uiFill(std::min(px(i), px(i + 1)) - HALF, std::min(py(i), py(i + 1)) - HALF,
                   std::max(px(i), px(i + 1)) + HALF, std::max(py(i), py(i + 1)) + HALF, color);
        }
    }
    pros::screen::set_pen(UI_BLUE);
    pros::screen::fill_circle(px(0), py(0), 10);
}

// Returns false if the person went back before anything ran.
inline bool combinedPIDValidation() {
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

    // RESET: drop any edits made on this screen
    auto useCurrentGains = [&]() {
        lateralKP = lateral_controller.kP;
        lateralKD = lateral_controller.kD;
        angularKP = angular_controller.kP;
        angularKD = angular_controller.kD;
    };
    
    bool start = uiValueScreen("PATH VALUES", "Drive  kP / kD", "Turn  kP / kD",
        [&](int i, char* text, size_t size) {
            snprintf(text, size, "%.1f / %.1f", i ? angularKP : lateralKP, i ? angularKD : lateralKD);
        },
        [&](int i) {
            if (i == 0) {
                if (inputDecimal("Drive kP", 0.3, 15.0, lateralKP)) inputDecimal("Drive kD", 0.0, 60.0, lateralKD);
            } else {
                if (inputDecimal("Turn kP", 0.5, 20.0, angularKP)) inputDecimal("Turn kD", 2.0, 80.0, angularKD);
            }
        },
        useCurrentGains);
    if (!start) {
        // Leave without running any tests or changing any gains
        if (lf) fclose(lf);
        return false;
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
        const char* space;     // Floor needed in front of the robot
        const char* side;      // Which side of the robot has to be clear
        int legs;              // Straight drives in the path
        float corners[5][2];   // Start and end of each leg, for the picture
    };
    SubTest tests[7] = {
        {"24\" Fwd+Right 24\"",  "24 Fwd+Rt 24",
         "Move 24\" fwd, turn right 90, move 24\"",
         "24 x 24\"", "to the right", 2, {{0, 0}, {0, 24}, {24, 24}}},
        {"24\" Fwd+Left 24\"",   "24 Fwd+Lt 24",
         "Move 24\" fwd, turn left 90, move 24\"",
         "24 x 24\"", "to the left", 2, {{0, 0}, {0, 24}, {-24, 24}}},
        {"24\" Square CW",       "24 Sq CW",
         "24\" square clockwise (4 sides, returns to start)",
         "24 x 24\"", "to the right", 4, {{0, 0}, {0, 24}, {24, 24}, {24, 0}, {0, 0}}},
        {"24\" Square CCW",      "24 Sq CCW",
         "24\" square counter-clockwise (4 sides, returns to start)",
         "24 x 24\"", "to the left", 4, {{0, 0}, {0, 24}, {-24, 24}, {-24, 0}, {0, 0}}},
        {"48\" Fwd+Right 48\"",  "48 Fwd+Rt 48",
         "Move 48\" fwd, turn right 90, move 48\"",
         "48 x 48\"", "to the right", 2, {{0, 0}, {0, 48}, {48, 48}}},
        {"48\" Fwd+Left 48\"",   "48 Fwd+Lt 48",
         "Move 48\" fwd, turn left 90, move 48\"",
         "48 x 48\"", "to the left", 2, {{0, 0}, {0, 48}, {-48, 48}}},
        {"120x48 Rect CW",       "120x48 Rect CW",
         "Rectangle 120x48 CW (4 sides, returns to start)",
         "120 x 48\"", "to the right", 4, {{0, 0}, {0, 120}, {48, 120}, {48, 0}, {0, 0}}},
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

    // Shows where to put the robot for test `next`, then READY or SKIP.
    // Returns true for SKIP. After a hand push somebody is holding the robot,
    // so it never starts by itself then.
    auto promptNextTest = [&](int next, bool afterPush) -> bool {
        char title[16], note[32] = "";
        snprintf(title, sizeof(title), "PATH %d/%d", next + 1, NUM_TESTS);
        if (next > 0 && testCompleted[next - 1])
            snprintf(note, sizeof(note), "last error %.1f\"", testPosErr[next - 1]);
        const int legDone[4] = {-1, -1, -1, -1};
        uiScreen(title, note);
        uiPath(tests[next].corners, tests[next].legs, legDone, -1);
        uiText(UI_SMALL, 240, 48, 230, UIAlign::LEFT, UI_GRAY, UI_BLACK, "Clear floor");
        uiText(UI_LARGE, 238, 72, 234, UIAlign::LEFT, UI_WHITE, UI_BLACK, "%s", tests[next].space);
        uiText(UI_MEDIUM, 240, 124, 230, UIAlign::LEFT, UI_AMBER, UI_BLACK, "%s", tests[next].side);

        controller.print(0, 0, "Next:%s", tests[next].ctrlName);
        return waitReadyOrSkip(afterPush ? 0 : 30);
    };

    bool skipNext = promptNextTest(0, false);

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
        char title[16];
        snprintf(title, sizeof(title), "PATH %d/%d", t + 1, NUM_TESTS);
        int legDone[4] = {-1, -1, -1, -1};
        int leg = 0;  // leg being driven, or driven last
        uiScreen(title);
        uiPath(tests[t].corners, tests[t].legs, legDone, 0);
        uiText(UI_SMALL, 330, 200, 140, UIAlign::RIGHT, UI_AMBER, UI_BLACK, "hands off");

        // The error of the last step, next to the path
        auto showError = [&](double error, const char* unit, const char* label, bool good) {
            uiText(UI_LARGE, 240, 60, 230, UIAlign::CENTER, good ? UI_GREEN : UI_RED, UI_BLACK, "%.1f%s", error, unit);
            uiText(UI_SMALL, 240, 124, 230, UIAlign::CENTER, UI_GRAY, UI_BLACK, "%s", label);
        };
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
                uiText(UI_SMALL, 244, 6, 226, UIAlign::RIGHT, UI_AMBER, UI_BLACK, "LOW BATTERY");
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
            uiPath(tests[t].corners, tests[t].legs, legDone, leg);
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

            legDone[leg] = pe < 1.0;
            uiPath(tests[t].corners, tests[t].legs, legDone, -1);
            showError(pe, "\"", "position", legDone[leg]);
            leg++;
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

            showError(ae, UI_DEG, "turn", ae < 2.0);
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

        // The robot has stopped, so take SKIP and the warning away
        uiFill(SKIP_BUTTON.x0, SKIP_BUTTON.y0, SKIP_BUTTON.x1, SKIP_BUTTON.y1, UI_BLACK);
        uiFill(330, 200, 469, 224, UI_BLACK);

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

        showError(finalPE, "\"", "end position", finalPE < 2.0);

        controller.print(0, 0, "T%d pe=%.1f ae=%.1f", t + 1, finalPE, finalAE);

        closeTestTrajectoryFile(t);
        if (!lastTest) skipNext = promptNextTest(t + 1, false);
    }

    // ─── SESSION SUMMARY & INSIGHTS ─────────────────────────────────
    double totalPosErr = 0, totalAngErr = 0;
    double maxPosErr = 0, maxAngErr = 0;
    int completedCount = 0;

    for (int i = 0; i < NUM_TESTS; i++) {
        if (!testCompleted[i]) continue;
        completedCount++;
        totalPosErr += testPosErr[i];
        totalAngErr += testAngErr[i];
        maxPosErr = std::max(maxPosErr, testPosErr[i]);
        maxAngErr = std::max(maxAngErr, testAngErr[i]);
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
    {
        char title[24], position[16] = "-", angle[16] = "-";
        snprintf(title, sizeof(title), "PATH  %d OF %d RUN", completedCount, NUM_TESTS);
        uiScreen(title);
        if (completedCount > 0) {
            snprintf(position, sizeof(position), "%.1f\"", avgPosErr);
            snprintf(angle, sizeof(angle), "%.1f" UI_DEG, avgAngErr);
        }
        uiValueBox(10, 38, 235, 140, "Average position error", position,
                   completedCount == 0 ? UI_GRAY : avgPosErr < 2.0 ? UI_GREEN : UI_RED);
        uiValueBox(245, 38, 470, 140, "Average turn error", angle,
                   completedCount == 0 ? UI_GRAY : avgAngErr < 3.0 ? UI_GREEN : UI_RED);

        // Position error of each path, in order
        for (int i = 0; i < NUM_TESTS; i++) {
            int x = 10 + i * 66;
            uiBox(x, 150, x + 63, 198, UI_CARD);
            if (testCompleted[i]) {
                uiText(UI_MEDIUM, x + 4, 158, 56, UIAlign::CENTER, testPosErr[i] < 2.0 ? UI_GREEN : UI_RED, UI_CARD,
                       "%.1f", testPosErr[i]);
            } else {
                uiText(UI_MEDIUM, x + 4, 158, 56, UIAlign::CENTER, UI_GRAY, UI_CARD, "-");
            }
        }
    }

    if (completedCount == 0) controller.print(0, 0, "All skipped    ");
    else controller.print(0, 0, "PE:%.1f AE:%.1f", avgPosErr, avgAngErr);
    controller.print(1, 0, "See brain + logs");

    return true;  // the menu keeps this screen up until a tap
}
