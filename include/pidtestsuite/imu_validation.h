#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/push_check.h"

// Runs the interactive IMU validation suite on the V5 brain.
// 5 automated tests: Static Drift, Motor Vibration, Drive Vibration, 360 Rotation, 3x Consistency.
// Results displayed on brain screen and logged to /usd/imu_validation.csv.
// Returns false if the person went back before anything ran.
inline bool validateIMU() {
    // --- Open log file on SD card ---
    FILE* vf = fopen("/usd/imu_validation.csv", "w");
    if (vf) {
        fprintf(vf, "timestamp_ms,event_type,test,metric,value,pass_fail,threshold,detail\n");
    }
    auto logEvent = [&](const char* eventType, const char* test, const char* metric,
                        double value, bool pass, double threshold, const char* detail) {
        if (vf) {
            fprintf(vf, "%lu,%s,%s,%s,%.4f,%s,%.4f,%s\n",
                    (unsigned long)pros::millis(), eventType, test, metric, value,
                    pass ? "PASS" : "FAIL", threshold, detail);
            fflush(vf);
        }
    };

    // Test results storage (for re-run support and final summary)
    bool testPassed[5] = {false, false, false, false, false};
    bool testDone[5] = {false, false, false, false, false}; // has a result (false = skipped)
    int  testRunCount[5] = {0, 0, 0, 0, 0};
    double testMaxDev[5] = {0, 0, 0, 0, 0};    // secondary metric
    const char* testNames[5] = {"Static Drift", "Motor Vibration", "Drive Vibration", "Turn Accuracy", "3x Rotation"};
    // Variables that persist across re-runs
    double staticDrift = 0, motorDrift = 0, driveDrift = 0, err360 = 0, totalAccumulated = 0;
    double maxDeviation = 0;

    // Short names for the screen (testNames go to the log)
    const char* shortNames[5] = {"STILL", "MOTORS", "DRIVE", "TURNS", "SPINS"};
    const char* fixes[5] = {"Keep the robot still and level", "Move the IMU away from motors",
                            "Mount the IMU tighter", "Tune TURN first", "Line up again, then check mount"};

    // While a test runs: what the person has to do, the drift so far and a progress bar
    auto showRunning = [&](int testIdx, const char* todo, uint32_t color) {
        char title[24];
        snprintf(title, sizeof(title), "IMU %d/5  %s", testIdx + 1, shortNames[testIdx]);
        uiScreen(title);
        uiText(UI_LARGE, 10, 40, 460, UIAlign::CENTER, color, UI_BLACK, "%s", todo);
    };
    auto showDrift = [&](double drift, int pct) {
        uiText(UI_MEDIUM, 10, 104, 460, UIAlign::CENTER, UI_GRAY, UI_BLACK, "drift %.2f" UI_DEG, std::fabs(drift));
        drawProgressBar(10, 154, 460, 14, pct, UI_BLUE);
    };

    const UIButton btnRerun = { 10, 184, 157, 232, UI_CARD,  "AGAIN"};
    // Left to right in the same order the controller's LEFT and RIGHT step through them
    const UIButton btnNext  = {323, 184, 470, 232, UI_GREEN, "NEXT"};
    const UIButton btnSkip  = {167, 184, 313, 232, UI_CARD,  "SKIP"};

    // After a test: show result with highlighted buttons, full controller navigation
    // Left/Right to navigate, A to select, B to re-run
    auto showTestResult = [&](int testIdx, bool pass, double value, double limit) -> bool {
        drainTouch();
        
        // Track selected button: 0=AGAIN, 1=SKIP, 2=NEXT
        int selectedBtn = 2;  // Start with NEXT highlighted
        uint32_t lastNavTime = 0;
        bool showSkip = (testRunCount[testIdx] >= 2);
        bool screenDirty = true;
        bool firstDraw = true;
        
        while (true) {
            // Redraw screen with button highlighting
            if (screenDirty) {
                if (firstDraw) {
                    char title[24];
                    snprintf(title, sizeof(title), "IMU %d/5  %s", testIdx + 1, shortNames[testIdx]);
                    uiScreen(title);
                    uint32_t color = pass ? UI_GREEN : UI_RED;
                    uiIcon(pass ? ICON_CHECK : ICON_CROSS, UI_ICON_LARGE, 24, 46, color, UI_BLACK);
                    uiText(UI_LARGE, 126, 38, 344, UIAlign::LEFT, color, UI_BLACK, "%.2f" UI_DEG, std::fabs(value));
                    uiText(UI_SMALL, 128, 96, 342, UIAlign::LEFT, UI_GRAY, UI_BLACK, "limit %.1f" UI_DEG, limit);
                    if (!pass) uiText(UI_SMALL, 10, 146, 460, UIAlign::CENTER, UI_AMBER, UI_BLACK, "%s", fixes[testIdx]);
                    firstDraw = false;
                }
                drawButton(btnRerun, selectedBtn == 0);
                if (showSkip) drawButton(btnSkip, selectedBtn == 1);
                drawButton(btnNext, selectedBtn == 2);

                screenDirty = false;
            }

            controller.print(0, 0, "T%d:%s %s", testIdx + 1, pass ? "PASS" : "FAIL", testNames[testIdx]);
            controller.print(1, 0, "A=%s B=Again  ", selectedBtn == 0 ? "Again" : selectedBtn == 1 ? "Skip" : "Next");

            // Handle touchscreen taps
            if (buttonHit(btnRerun)) {
                drainTouch();
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "rerun_requested",
                         (double)testRunCount[testIdx], true, 0,
                         "Operator chose to re-run test (touchscreen)");
                return true;
            }
            if (buttonHit(btnNext)) {
                drainTouch();
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "accepted_result",
                         (double)testRunCount[testIdx], pass, 0,
                         pass ? "Result accepted (touchscreen)" : "Failed result accepted, moving on (touchscreen)");
                return false;
            }
            if (showSkip && buttonHit(btnSkip)) {
                drainTouch();
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "skipped",
                         (double)testRunCount[testIdx], false, 0,
                         "Operator skipped test (touchscreen)");
                return false;
            }

            // Handle controller navigation
            uint32_t now = pros::millis();
            if (now - lastNavTime >= 120) {
                const bool left = controller.get_digital(DIGITAL_LEFT);
                if (left || controller.get_digital(DIGITAL_RIGHT)) {
                    selectedBtn = std::max(0, std::min(2, selectedBtn + (left ? -1 : 1)));
                    if (selectedBtn == 1 && !showSkip) selectedBtn = left ? 0 : 2;
                    screenDirty = true;
                    lastNavTime = now;
                }
            }

            // Handle A button (SELECT current button)
            if (controller.get_digital_new_press(DIGITAL_A)) {
                pros::delay(300);
                if (selectedBtn == 0) {
                    logEvent("OPERATOR", testNames[testIdx], "rerun_requested",
                             (double)testRunCount[testIdx], true, 0,
                             "Operator chose to re-run test (A button)");
                    return true;
                } else if (selectedBtn == 2) {
                    logEvent("OPERATOR", testNames[testIdx], "accepted_result",
                             (double)testRunCount[testIdx], pass, 0,
                             pass ? "Result accepted (A button)" : "Failed result accepted, moving on (A button)");
                    return false;
                } else if (selectedBtn == 1) {
                    logEvent("OPERATOR", testNames[testIdx], "skipped",
                             (double)testRunCount[testIdx], false, 0,
                             "Operator skipped test (A button)");
                    return false;
                }
            }

            // Handle B button (RE-RUN shortcut)
            if (controller.get_digital_new_press(DIGITAL_B)) {
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "rerun_requested",
                         (double)testRunCount[testIdx], true, 0,
                         "Operator chose to re-run test (B button shortcut)");
                return true;
            }

            pros::delay(50);
        }
    };

    // SKIP: stop, then check the odom pod by hand. A test that already has a
    // result from an earlier run keeps it.
    bool afterPush = false; // somebody is at the robot, so do not auto-start
    auto skipTest = [&](int testIdx) {
        logEvent("OPERATOR", testNames[testIdx], "skipped_to_push_check",
                 (double)testRunCount[testIdx], true, 0,
                 testDone[testIdx] ? "Re-run skipped, earlier result kept" : "Test skipped");
        handPushCheck();
        afterPush = true;
    };

    logEvent("SESSION", "ALL", "session_start", 0, true, 0,
             "Interactive IMU validation session started");

    // ─── WELCOME SCREEN ─────────────────────────────────────────────
    controller.print(0, 0, "IMU Validation");
    if (imu.is_calibrating()) {
        uiPrepare("IMU", ICON_SENSOR, UI_AMBER, "WAIT", "IMU is calibrating");
        controller.print(1, 0, "IMU calibrating...");
        while (imu.is_calibrating()) pros::delay(50);
    }
    if (!uiIntro("IMU", ICON_SENSOR, "HANDS OFF", "First test: robot stands still", 60)) {
        if (vf) fclose(vf);
        return false;
    }

    pros::delay(500);
    imu.set_heading(0);
    chassis.setPose(0, 0, 0);
    pros::delay(200);

    // ═════════════════════════════════════════════════════════════════
    // TEST 1: STATIC DRIFT (10 seconds)
    // ═════════════════════════════════════════════════════════════════
    bool rerun = true;
    while (rerun) {
        testRunCount[0]++;
        logEvent("TEST_START", "StaticDrift", "run_number", (double)testRunCount[0], true, 0,
                 "Starting static drift test");

        showRunning(0, "DON'T TOUCH", UI_AMBER);
        controller.print(0, 0, "T1: DON'T TOUCH!");
        controller.print(1, 0, "Running 10s...");

        imu.set_heading(0);
        pros::delay(200);
        double headingStart = imu.get_heading();
        maxDeviation = 0.0;

        // Live display: show heading every second with progress bar
        for (int i = 0; i < 100; i++) {
            pros::delay(100);
            double h = imu.get_heading();
            double diff = h - headingStart;
            if (diff > 180.0) diff -= 360.0;
            if (diff < -180.0) diff += 360.0;
            if (std::fabs(diff) > maxDeviation) maxDeviation = std::fabs(diff);

            // Update live display every 500ms
            if (i % 5 == 0) {
                int pct = (i + 1);
                showDrift(diff, pct);
            }

            logEvent("SAMPLE", "StaticDrift", "heading", h, std::fabs(diff) < 0.5, 0.5, "");
        }

        double headingEnd = imu.get_heading();
        staticDrift = headingEnd - headingStart;
        if (staticDrift > 180.0) staticDrift -= 360.0;
        if (staticDrift < -180.0) staticDrift += 360.0;

        testPassed[0] = std::fabs(staticDrift) < 0.5;
        testMaxDev[0] = maxDeviation;

        logEvent("TEST_RESULT", "StaticDrift", "total_drift_deg", staticDrift, testPassed[0], 0.5, "");
        logEvent("TEST_RESULT", "StaticDrift", "max_deviation_deg", maxDeviation, maxDeviation < 0.5, 0.5, "");

        testDone[0] = true;
        rerun = showTestResult(0, testPassed[0], staticDrift, 0.5);
    }

    // ─── PREP FOR TEST 2 ────────────────────────────────────────────
    uiPrepare("IMU 2/5  MOTORS", ICON_WARNING, UI_RED, "HOLD ROBOT", "Wheels off the floor. Full speed!");
    controller.print(0, 0, "HOLD ROBOT!");
    // Full-power test: never start on a timer. Someone must confirm they have the robot.
    bool skip = waitReadyOrSkip(0);

    // ═════════════════════════════════════════════════════════════════
    // TEST 2: MOTOR VIBRATION (5 seconds)
    // ═════════════════════════════════════════════════════════════════
    if (skip) skipTest(1);
    rerun = !skip;
    while (rerun) {
        testRunCount[1]++;
        logEvent("TEST_START", "MotorVibration", "run_number", (double)testRunCount[1], true, 0,
                 "Starting motor vibration test");

        showRunning(1, "HOLD TIGHT", UI_RED);
        controller.print(0, 0, "T2: MOTORS ON!");
        controller.print(1, 0, "HOLD FIRMLY!");

        imu.set_heading(0);
        pros::delay(200);
        double headingStart = imu.get_heading();
        maxDeviation = 0.0;

        // Spin all motors
        SkipWatcher skipButton;
        L1.move_voltage(12000); L2.move_voltage(12000); L3.move_voltage(12000);
        R1.move_voltage(12000); R2.move_voltage(12000); R3.move_voltage(12000);

        for (int i = 0; i < 50; i++) {
            if (skipButton.wait(100)) break;
            double h = imu.get_heading();
            double diff = h - headingStart;
            if (diff > 180.0) diff -= 360.0;
            if (diff < -180.0) diff += 360.0;
            if (std::fabs(diff) > maxDeviation) maxDeviation = std::fabs(diff);

            if (i % 5 == 0) {
                int pct = (i + 1) * 2;
                showDrift(diff, pct);
            }

            logEvent("SAMPLE", "MotorVibration", "heading", h, std::fabs(diff) < 1.0, 1.0, "");
        }

        // Stop motors
        L1.move_voltage(0); L2.move_voltage(0); L3.move_voltage(0);
        R1.move_voltage(0); R2.move_voltage(0); R3.move_voltage(0);
        if (skipButton.pressed()) {
            skipTest(1);
            break;
        }

        double headingEnd = imu.get_heading();
        motorDrift = headingEnd - headingStart;
        if (motorDrift > 180.0) motorDrift -= 360.0;
        if (motorDrift < -180.0) motorDrift += 360.0;

        testPassed[1] = std::fabs(motorDrift) < 1.0;
        testMaxDev[1] = maxDeviation;

        logEvent("TEST_RESULT", "MotorVibration", "total_drift_deg", motorDrift, testPassed[1], 1.0, "");
        logEvent("TEST_RESULT", "MotorVibration", "max_deviation_deg", maxDeviation, maxDeviation < 1.0, 1.0, "");

        testDone[1] = true;
        rerun = showTestResult(1, testPassed[1], motorDrift, 1.0);
    }

    // ─── PREP FOR TEST 3 ────────────────────────────────────────────
    uiPrepare("IMU 3/5  DRIVE", ICON_DRIVE, UI_BLUE, "CLEAR 6 FEET", "Set it down. It drives forward.");
    controller.print(0, 0, "Clear 6ft ahead");
    skip = waitReadyOrSkip(afterPush ? 0 : 60);
    afterPush = false;

    // ═════════════════════════════════════════════════════════════════
    // TEST 3: DRIVE VIBRATION (48" straight line)
    // ═════════════════════════════════════════════════════════════════
    if (skip) skipTest(2);
    rerun = !skip;
    while (rerun) {
        testRunCount[2]++;
        logEvent("TEST_START", "DriveVibration", "run_number", (double)testRunCount[2], true, 0,
                 "Starting drive vibration test");

        showRunning(2, "STAND CLEAR", UI_AMBER);
        controller.print(0, 0, "T3: Driving 48\"");
        controller.print(1, 0, "STAND CLEAR!");

        // Reset heading and pose
        imu.set_heading(0);
        chassis.setPose(0, 0, 0);
        pros::delay(200);

        double headingStart = imu.get_heading();
        maxDeviation = 0.0;

        // Drive forward 48 inches asynchronously so we can sample heading
        SkipWatcher skipButton;
        chassis.moveToPoint(0, 48, 8000, {.forwards = true}, true);

        // Sample heading during the drive
        int samples = 0;
        while (samples < 80) { // 8s max timeout
            if (skipButton.wait(100)) break;
            samples++;

            double h = imu.get_heading();
            double diff = h - headingStart;
            if (diff > 180.0) diff -= 360.0;
            if (diff < -180.0) diff += 360.0;
            if (std::fabs(diff) > maxDeviation) maxDeviation = std::fabs(diff);

            lemlib::Pose p = chassis.getPose();
            double distTraveled = p.y;

            // Update live display every 300ms
            if (samples % 3 == 0) {
                int pct = std::min(100, (int)(distTraveled * 100.0 / 48.0));
                showDrift(diff, pct);
            }

            logEvent("SAMPLE", "DriveVibration", "heading", h, std::fabs(diff) < 2.0, 2.0, "");

            // Stop sampling once robot has reached target
            if (distTraveled >= 46.0) break;
        }

        // Ensure async motion is fully complete before proceeding
        if (skipButton.waitMotion()) {
            skipTest(2);
            break;
        }
        pros::delay(300);

        double headingEnd = imu.get_heading();
        driveDrift = headingEnd - headingStart;
        if (driveDrift > 180.0) driveDrift -= 360.0;
        if (driveDrift < -180.0) driveDrift += 360.0;

        lemlib::Pose finalPose = chassis.getPose();

        testPassed[2] = std::fabs(driveDrift) < 2.0;
        testMaxDev[2] = maxDeviation;

        logEvent("TEST_RESULT", "DriveVibration", "total_drift_deg", driveDrift, testPassed[2], 2.0, "");
        logEvent("TEST_RESULT", "DriveVibration", "max_deviation_deg", maxDeviation, maxDeviation < 2.0, 2.0, "");
        logEvent("TEST_RESULT", "DriveVibration", "distance_traveled", finalPose.y,
                 std::fabs(finalPose.y - 48.0) < 5.0, 48.0, "");

        testDone[2] = true;
        rerun = showTestResult(2, testPassed[2], driveDrift, 2.0);

        // If re-running, drive back to start position
        if (rerun) {
            showRunning(2, "DRIVING BACK", UI_AMBER);
            controller.print(0, 0, "Returning...");
            SkipWatcher returnSkip;
            chassis.moveToPoint(0, 0, 8000, {.forwards = false}, true); // async so SKIP can stop it
            if (returnSkip.waitMotion()) {
                skipTest(2);
                break;
            }
            pros::delay(500);
        }
    }

    // ─── PREP FOR TEST 4 ────────────────────────────────────────────
    uiPrepare("IMU 4/5  TURNS", ICON_TURN, UI_BLUE, "ROOM TO SPIN", "Set it down. Hands off.");
    controller.print(0, 0, "Set robot down");
    skip = waitReadyOrSkip(afterPush ? 0 : 60);
    afterPush = false;

    // ═════════════════════════════════════════════════════════════════
    // TEST 4: 360° ROTATION ACCURACY
    // ═════════════════════════════════════════════════════════════════
    if (skip) skipTest(3);
    rerun = !skip;
    while (rerun) {
        testRunCount[3]++;
        logEvent("TEST_START", "360Rotation", "run_number", (double)testRunCount[3], true, 0,
                 "Starting 360 rotation accuracy test");

        int results[4] = {-1, -1, -1, -1};
        uiMoving("IMU 4/5  TURNS", "", 4, 0, results, "90" UI_DEG);
        controller.print(0, 0, "T4: Turning...");

        // Reset BOTH chassis frame AND raw IMU heading to sync them
        imu.set_heading(0);
        chassis.setPose(0, 0, 0);
        pros::delay(200);

        float targets[4] = {90, 180, 270, 0};
        double errs[4];

        SkipWatcher skipButton;
        for (int s = 0; s < 4; s++) {
            uint32_t tBefore = pros::millis();
            chassis.turnToHeading(targets[s], 2000, {}, true); // async so SKIP can stop it
            if (skipButton.waitMotion()) break;
            uint32_t tAfter = pros::millis();
            if (skipButton.wait(500)) break;
            // Use chassis theta (PID reference frame) as primary, log raw IMU too
            lemlib::Pose cp = chassis.getPose();
            double chassisHeading = cp.theta;
            // Normalize chassis heading to [0, 360)
            while (chassisHeading < 0) chassisHeading += 360;
            while (chassisHeading >= 360) chassisHeading -= 360;
            double rawIMU = imu.get_heading();
            errs[s] = std::fabs(chassisHeading - targets[s]);
            if (errs[s] > 180) errs[s] = 360 - errs[s];

            // Green dot if within 5.0° (pass threshold), red if not
            bool ok = errs[s] < 5.0;
            results[s] = ok;
            if (s < 3) {
                char target[16];
                snprintf(target, sizeof(target), "%.0f" UI_DEG, targets[s + 1]);
                uiMoving("IMU 4/5  TURNS", "", 4, s + 1, results, target);
                drawButton(SKIP_BUTTON);
            }

            char detail[64];
            snprintf(detail, sizeof(detail), "settle=%lums imu_raw=%.2f",
                     (unsigned long)(tAfter - tBefore), rawIMU);
            logEvent("TEST_DATA", "360Rotation", "waypoint", chassisHeading, ok, 5.0, detail);

            controller.print(1, 0, "%d/4 done", s + 1);
        }

        if (skipButton.pressed()) {
            skipTest(3);
            break;
        }

        err360 = errs[3];

        testPassed[3] = 0;
        testMaxDev[3] = 0;
        for (int i = 0; i < 4; i++) if (errs[i] > testMaxDev[3]) testMaxDev[3] = errs[i];
        // PASS: Worst waypoint within 5° (IMU can track rotations with default PID)
        testPassed[3] = testMaxDev[3] < 5.0;

        logEvent("TEST_RESULT", "360Rotation", "max_waypoint_err", testMaxDev[3],
                 testPassed[3], 5.0, "");
        logEvent("TEST_RESULT", "360Rotation", "return_err", err360, true, 0, "");

        testDone[3] = true;
        rerun = showTestResult(3, testPassed[3], testMaxDev[3], 5.0);
    }

    // ─── PREP FOR TEST 5 ────────────────────────────────────────────
    uiPrepare("IMU 5/5  SPINS", ICON_TAPE, UI_AMBER, "ON THE TAPE", "Line it up. It spins 3 times.");
    controller.print(0, 0, "Last test next");
    // The IMU can't check itself, so a person lines the robot up with a tape line
    // before and after the spins. Never on a timer: a missed line-up means a wrong result.
    auto waitForPerson = [&](const char* ctrlMsg) {
        drainTouch();
        drawButton(READY_BUTTON);
        controller.print(1, 0, "%s", ctrlMsg);
        while (!buttonHit(READY_BUTTON) && !controller.get_digital_new_press(DIGITAL_A)) {
            pros::delay(50);
        }
        drainTouch();
        pros::delay(300);
    };
    skip = waitReadyOrSkip(0);
    afterPush = false;

    // ═════════════════════════════════════════════════════════════════
    // TEST 5: HEADING CONSISTENCY (3 full rotations)
    // ═════════════════════════════════════════════════════════════════
    if (skip) skipTest(4);
    rerun = !skip;
    while (rerun) {
        testRunCount[4]++;
        logEvent("TEST_START", "Consistency", "run_number", (double)testRunCount[4], true, 0,
                 "Starting 3x consistency test");

        int results[3] = {-1, -1, -1};
        uiMoving("IMU 5/5  SPINS", "", 3, 0, results, "1", "of 3 spins");
        controller.print(0, 0, "T5: 3x Spins");

        chassis.setPose(0, 0, 0);
        imu.set_heading(0);
        pros::delay(200);

        SkipWatcher skipButton;
        // Turns, then lets the robot settle. Does nothing once SKIP was tapped.
        auto turnAndSettle = [&](float heading, int settleMs) {
            if (skipButton.pressed()) return;
            chassis.turnToHeading(heading, 1500, {}, true); // async so SKIP can stop it
            if (!skipButton.waitMotion()) skipButton.wait(settleMs);
        };

        for (int rot = 0; rot < 3; rot++) {
            controller.print(1, 0, "Spin %d/3...", rot + 1);

            turnAndSettle(90, 300);
            turnAndSettle(180, 300);
            turnAndSettle(270, 300);
            turnAndSettle(0, 500);
            if (skipButton.pressed()) break;

            double hEnd = imu.get_heading();
            double err = hEnd;
            if (err > 180) err = 360 - err;

            // Green dot if within 5.0° (reasonable per-rotation error), red if not
            bool rotOk = err < 5.0;
            results[rot] = rotOk;

            char label[32];
            snprintf(label, sizeof(label), "rotation_%d_err", rot + 1);
            logEvent("TEST_DATA", "Consistency", label, err, rotOk, 5.0, "");

            if (rot < 2) {
                uiMoving("IMU 5/5  SPINS", "", 3, rot + 1, results, rot == 0 ? "2" : "3", "of 3 spins");
                drawButton(SKIP_BUTTON);
            }
        }

        if (skipButton.pressed()) {
            skipTest(4);
            break;
        }

        uiPrepare("IMU 5/5  SPINS", ICON_TAPE, UI_AMBER, "BACK ON TAPE", "Line it up exactly as before");
        controller.print(0, 0, "Line up again");
        waitForPerson("On line? A=Done");

        // The robot now really faces where it started, so any heading left is IMU error
        totalAccumulated = std::fabs(std::remainder(imu.get_heading(), 360.0));
        // PASS: IMU error < 12° over 3 rotations (~4°/rotation average)
        testPassed[4] = totalAccumulated < 12.0;

        logEvent("TEST_RESULT", "Consistency", "accumulated_err", totalAccumulated,
                 testPassed[4], 12.0, "");

        testDone[4] = true;
        rerun = showTestResult(4, testPassed[4], totalAccumulated, 12.0);
    }

    // ═════════════════════════════════════════════════════════════════
    // INTERACTIVE FINAL SUMMARY
    // ═════════════════════════════════════════════════════════════════
    int passed = (int)testPassed[0] + (int)testPassed[1] + (int)testPassed[2] + (int)testPassed[3] + (int)testPassed[4];

    int skippedTests = 0;
    for (int i = 0; i < 5; i++) if (!testDone[i]) skippedTests++;
    auto failed = [&](int i) { return testDone[i] && !testPassed[i]; };

    char title[24];
    snprintf(title, sizeof(title), "IMU  %d OF 5 PASSED", passed);
    uiScreen(title);

    // One box per test: green passed, red failed, gray skipped
    for (int i = 0; i < 5; i++) {
        int x = 10 + i * 93;
        uint32_t color = !testDone[i] ? UI_GRAY : testPassed[i] ? UI_GREEN : UI_RED;
        uiBox(x, 42, x + 87, 138, UI_CARD);
        if (testDone[i]) uiIcon(testPassed[i] ? ICON_CHECK : ICON_CROSS, UI_ICON_MEDIUM, x + 24, 54, color, UI_CARD);
        else uiText(UI_SMALL, x + 4, 62, 80, UIAlign::CENTER, color, UI_CARD, "skipped");
        uiText(UI_SMALL, x + 4, 104, 80, UIAlign::CENTER, UI_WHITE, UI_CARD, "%s", shortNames[i]);
    }

    // The most basic problem first: fixing it may fix the others too
    int firstFailed = 0;
    while (firstFailed < 5 && !failed(firstFailed)) firstFailed++;
    if (firstFailed < 5) {
        uiText(UI_MEDIUM, 10, 154, 460, UIAlign::CENTER, UI_AMBER, UI_BLACK, "%s", fixes[firstFailed]);
    } else {
        uiText(UI_MEDIUM, 10, 154, 460, UIAlign::CENTER, passed == 5 ? UI_GREEN : UI_GRAY, UI_BLACK, "%s",
               passed == 5 ? "IMU IS GOOD" : "No failures");
    }

    // Insight-based recommendations
    if (passed == 5) {
        logEvent("INSIGHT", "Summary", "overall", (double)passed, true, 5, "All tests passed");
    } else if (passed + skippedTests == 5) {
        logEvent("INSIGHT", "Summary", "overall", (double)passed, true, 5, "No failures, some tests skipped");
    } else {
        if (failed(0)) {
            logEvent("RECOMMENDATION", "StaticDrift", "action", staticDrift, false, 0.5,
                     "Check mounting level and vibration isolation");
        }
        if (failed(1)) {
            logEvent("RECOMMENDATION", "MotorVibration", "action", motorDrift, false, 1.0,
                     "Move IMU away from drive motors or add shielding");
        }
        if (failed(2)) {
            logEvent("RECOMMENDATION", "DriveVibration", "action", driveDrift, false, 2.0,
                     "IMU drifts under real driving - check mount and dampening");
        }
        if (failed(3)) {
            logEvent("RECOMMENDATION", "360Rotation", "action", err360, false, 5.0,
                     "Turns end off target - tune the angular PID");
        }
        if (failed(4)) {
            logEvent("RECOMMENDATION", "Consistency", "action", totalAccumulated, false, 12.0,
                     "IMU disagrees with the tape line - check line-up, mount, then IMU");
        }
    }

    // Cross-test insights
    if (failed(0) && failed(1)) {
        logEvent("INSIGHT", "CrossTest", "static_and_motor_fail", 0, false, 0,
                 "Both static and motor tests failed - IMU likely badly positioned");
    }
    if (testPassed[0] && failed(1)) {
        logEvent("INSIGHT", "CrossTest", "motor_only_fail", 0, false, 0,
                 "Static OK but motor fails - EMI interference likely cause");
    }
    if (testPassed[1] && failed(2)) {
        logEvent("INSIGHT", "CrossTest", "drive_vibration_fail", 0, false, 0,
                 "Motor EMI OK but drive fails - real vibration from ground contact affects IMU");
    }
    if (testPassed[0] && testPassed[1] && testPassed[2] && failed(3)) {
        logEvent("INSIGHT", "CrossTest", "rotation_only_fail", 0, false, 0,
                 "Passive tests OK but turns end off target - tune the angular PID");
    }

    // Log run count insights
    for (int i = 0; i < 5; i++) {
        if (testRunCount[i] > 1) {
            char detail[64];
            snprintf(detail, sizeof(detail), "%s ran %d times (operator re-ran)",
                     testNames[i], testRunCount[i]);
            logEvent("INSIGHT", testNames[i], "rerun_count", (double)testRunCount[i],
                     testPassed[i], 0, detail);
        }
    }

    logEvent("SESSION", "ALL", "session_end", (double)passed, passed == 5, 5,
             "Validation session complete");

    controller.print(0, 0, "IMU: %d/5 %s", passed, passed == 5 ? "GOOD" : "CHECK");
    controller.print(1, 0, "See brain screen");

    if (vf) fclose(vf);
    return true;
}
