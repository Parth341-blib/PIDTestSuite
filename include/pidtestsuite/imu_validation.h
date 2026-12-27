#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/push_check.h"

// Runs the interactive IMU validation suite on the V5 brain.
// 5 automated tests: Static Drift, Motor Vibration, Drive Vibration, 360 Rotation, 3x Consistency.
// Results displayed on brain screen and logged to /usd/imu_validation.csv.
inline void validateIMU() {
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
    double testValues[5] = {0, 0, 0, 0, 0};    // primary metric per test
    double testMaxDev[5] = {0, 0, 0, 0, 0};    // secondary metric
    const char* testNames[5] = {"Static Drift", "Motor Vibration", "Drive Vibration", "Turn Accuracy", "3x Rotation"};
    // Variables that persist across re-runs
    double staticDrift = 0, motorDrift = 0, driveDrift = 0, err360 = 0, totalAccumulated = 0;
    double maxDeviation = 0;
    double h90 = 0, h180 = 0, h270 = 0, h360 = 0;
    double err90 = 0, err180 = 0, err270 = 0;
    double rotationErrors[3] = {0, 0, 0};

    // ─── TOUCHSCREEN BUTTON HELPERS ─────────────────────────────────
    // Common buttons (uses UIButton from brain_ui.h)
    UIButton btnReady   = {170, 200, 310, 235, 0x44CC44, "READY", ""};
    UIButton btnRerun   = { 20, 200, 160, 235, 0xFF8800, "RE-RUN", ""};
    // Left to right in the same order the controller's LEFT and RIGHT step through them
    UIButton btnNext    = {170, 200, 310, 235, 0x4488FF, "NEXT", ""};
    UIButton btnSkip    = {320, 200, 460, 235, 0x888888, "SKIP", ""};

    // Draw a horizontal progress bar at y position
    auto drawProgressBar = [](int x, int y, int w, int h, int pct, uint32_t fg, uint32_t bg) {
        pros::screen::set_pen(bg);
        pros::screen::fill_rect(x, y, x + w, y + h);
        int filled = (w * pct) / 100;
        pros::screen::set_pen(fg);
        pros::screen::fill_rect(x, y, x + filled, y + h);
    };

    // After a test: show result with highlighted buttons, full controller navigation
    // Left/Right to navigate, A to select, B to re-run
    auto showTestResult = [&](int testIdx, bool pass, const char* headline,
                              const char* line1, const char* line2) -> bool {
        drainTouch();
        
        // Track selected button: 0=RE-RUN, 1=NEXT, 2=SKIP
        int selectedBtn = 1;  // Start with NEXT highlighted
        uint32_t lastNavTime = 0;
        bool showSkip = (testRunCount[testIdx] >= 2);
        bool screenDirty = true;
        
        while (true) {
            // Redraw screen with button highlighting
            if (screenDirty) {
                pros::screen::erase();
                pros::screen::set_pen(pass ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
                uiPrint(TEXT_MEDIUM, 5, 5, "Test %d: %s - %s",
                                    testIdx + 1, testNames[testIdx], pass ? "PASS" : "FAIL");
                pros::screen::set_pen(0xFFFFFF);
                uiPrint(TEXT_SMALL, 5, 30, "%s", headline);
                uiPrint(TEXT_SMALL, 5, 50, "%s", line1);
                if (line2[0]) uiPrint(TEXT_SMALL, 5, 68, "%s", line2);

                // Show run count
                pros::screen::set_pen(0xAAAAAA);
                uiPrint(TEXT_SMALL, 5, 90, "  (Run #%d for this test)", testRunCount[testIdx]);

                // Explain what the result means
                pros::screen::set_pen(0xFFFF00);
                if (!pass) {
                    const char* hints[5] = {
                        "TIP: Ensure robot is perfectly still on level surface. Check for air currents.",
                        "TIP: Move IMU further from motors. Check wiring for EMI shielding.",
                        "TIP: Real driving vibration corrupts heading. Check IMU mount rigidity.",
                        "TIP: Turns end off target. Tune the angular PID, then re-run.",
                        "TIP: IMU disagrees with the tape line. Line up again and re-run, then check mount."
                    };
                    uiPrintWrapped(5, 110, hints[testIdx]);
                } else {
                    uiPrint(TEXT_SMALL, 5, 110, "Good result! IMU performing well on this metric.");
                }

                // Draw buttons
                drawButton(btnRerun);
                drawButton(btnNext);
                if (showSkip) drawButton(btnSkip);
                
                // Highlight selected button with a white border
                UIButton* selectedBtnPtr = nullptr;
                if (selectedBtn == 0) selectedBtnPtr = &btnRerun;
                else if (selectedBtn == 1) selectedBtnPtr = &btnNext;
                else if (selectedBtn == 2) selectedBtnPtr = &btnSkip;
                
                if (selectedBtnPtr) {
                    drawButtonHighlight(*selectedBtnPtr);
                }

                // Help text
                pros::screen::set_pen(0x888888);
                if (showSkip) {
                    uiPrint(TEXT_SMALL, 5, 150, "L/R=Navigate | A=Select | B=Re-run");
                } else {
                    uiPrint(TEXT_SMALL, 5, 150, "L/R=Navigate | A=Select | B=Re-run");
                }

                screenDirty = false;
            }

            controller.print(0, 0, "T%d:%s %s", testIdx + 1, pass ? "PASS" : "FAIL", testNames[testIdx]);
            if (showSkip) {
                controller.print(1, 0, "Sel:%s | L/R=Nav | A=Sel | B=Run", 
                                 selectedBtn == 0 ? "RUN" : (selectedBtn == 1 ? "NEXT" : "SKIP"));
            } else {
                controller.print(1, 0, "Sel:%s | L/R=Nav | A=Sel | B=Run",
                                 selectedBtn == 0 ? "RUN" : "NEXT");
            }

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
                if (controller.get_digital(DIGITAL_LEFT)) {
                    selectedBtn--;
                    if (selectedBtn < 0) selectedBtn = showSkip ? 2 : 1;
                    screenDirty = true;
                    lastNavTime = now;
                }
                if (controller.get_digital(DIGITAL_RIGHT)) {
                    selectedBtn++;
                    if (selectedBtn > (showSkip ? 2 : 1)) selectedBtn = 0;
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
                } else if (selectedBtn == 1) {
                    logEvent("OPERATOR", testNames[testIdx], "accepted_result",
                             (double)testRunCount[testIdx], pass, 0,
                             pass ? "Result accepted (A button)" : "Failed result accepted, moving on (A button)");
                    return false;
                } else if (selectedBtn == 2) {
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
    UIButton btnReadyWelcome = {340, 200, 475, 235, 0x44CC44, "READY", ""};
    
    bool readySelected = false;
    int countdownSec = 60;
    int shownSec = -1;
    uint32_t countdownStartTime = pros::millis();
    bool screenDirty = true;
    
    while (!readySelected && countdownSec > 0) {
        uint32_t elapsedMs = pros::millis() - countdownStartTime;
        countdownSec = 60 - (elapsedMs / 1000);
        
        if (screenDirty) {
            pros::screen::erase();
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_MEDIUM, 5, 5, "=== IMU VALIDATION SUITE ===");
            uiPrint(TEXT_SMALL, 5, 28, "5 automated tests with operator interaction");
            uiPrint(TEXT_SMALL, 5, 48, "OVERVIEW:");
            pros::screen::set_pen(0x44CC44);
            uiPrint(TEXT_SMALL, 5, 65, "  T1: Static Drift    - robot still for 10s");
            uiPrint(TEXT_SMALL, 5, 80, "  T2: Motor Vibration - motors at 100%%, 5s");
            uiPrint(TEXT_SMALL, 5, 95, "  T3: Drive Vibration - drive 48\" straight");
            uiPrint(TEXT_SMALL, 5, 110, "  T4: Rotation Track  - IMU heading accuracy");
            uiPrint(TEXT_SMALL, 5, 125, "  T5: Drift Check     - cumulative error");
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_SMALL, 5, 145, "After each test you can RE-RUN or continue.");
            
            // Draw READY button
            drawButton(btnReadyWelcome);
            
            // Highlight READY button with a white border
            drawButtonHighlight(btnReadyWelcome);

            screenDirty = false;
            shownSec = -1;
        }
        if (countdownSec != shownSec) {
            pros::screen::set_pen(0x888888);
            uiPrint(TEXT_SMALL, 5, 160, "Auto-start in %d s | A=Ready Now | B=Cancel ", countdownSec);
            shownSec = countdownSec;
        }
        
        controller.print(0, 0, "IMU Validation");
        if (countdownSec > 0) {
            controller.print(1, 0, "Start in %ds | A=Now B=Cancel", countdownSec);
        } else {
            controller.print(1, 0, "A=Ready B=Cancel");
        }

        // Handle IMU calibration (check once)
        if (imu.is_calibrating()) {
            pros::screen::set_pen(0xFF8800);
            uiPrint(TEXT_SMALL, 5, 178, "  IMU calibrating... please wait");
            controller.print(1, 0, "IMU calibrating...");
            while (imu.is_calibrating()) pros::delay(50);
            pros::screen::set_pen(0x44CC44);
            uiPrint(TEXT_SMALL, 5, 178, "  IMU calibrated!                ");
            screenDirty = true;
        }

        // Handle A button (READY)
        if (controller.get_digital_new_press(DIGITAL_A)) {
            readySelected = true;
            pros::delay(300);
            break;
        }
        
        // Handle B button (CANCEL/BACK)
        if (controller.get_digital_new_press(DIGITAL_B)) {
            readySelected = false;
            drainTouch();
            return;  // Exit IMU validation entirely
        }
        
        // Handle touchscreen tap on READY button
        if (buttonHit(btnReadyWelcome)) {
            drainTouch();
            readySelected = true;
            pros::delay(300);
            break;
        }

        pros::delay(50);
    }
    
    // If countdown finished without user input, auto-start
    if (!readySelected && countdownSec <= 0) {
        readySelected = true;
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

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5, "Test 1: STATIC DRIFT (10s)");
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 28, "DO NOT TOUCH THE ROBOT!");
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 46, "Measures heading drift while stationary.");
        uiPrint(TEXT_SMALL, 5, 61, "Healthy IMU drifts < 0.5 deg over 10s.");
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
                drawProgressBar(5, 82, 470, 10, pct, 0x44CC44, 0x333333);
                pros::screen::set_pen(0xFFFFFF);
                uiPrint(TEXT_SMALL, 5, 98,
                    "  %.1fs  Heading: %.3f  Drift: %.3f  MaxDev: %.3f     ",
                    (i + 1) * 0.1, h, diff, maxDeviation);
            }

            logEvent("SAMPLE", "StaticDrift", "heading", h, std::fabs(diff) < 0.5, 0.5, "");
        }

        double headingEnd = imu.get_heading();
        staticDrift = headingEnd - headingStart;
        if (staticDrift > 180.0) staticDrift -= 360.0;
        if (staticDrift < -180.0) staticDrift += 360.0;

        testPassed[0] = std::fabs(staticDrift) < 0.5;
        testValues[0] = staticDrift;
        testMaxDev[0] = maxDeviation;

        logEvent("TEST_RESULT", "StaticDrift", "total_drift_deg", staticDrift, testPassed[0], 0.5, "");
        logEvent("TEST_RESULT", "StaticDrift", "max_deviation_deg", maxDeviation, maxDeviation < 0.5, 0.5, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "Total drift: %.4f deg (threshold: <0.5)", staticDrift);
        snprintf(l1, sizeof(l1), "Max deviation: %.4f deg", maxDeviation);
        snprintf(l2, sizeof(l2), "Drift rate: %.4f deg/s", staticDrift / 10.0);
        testDone[0] = true;
        rerun = showTestResult(0, testPassed[0], hl, l1, l2);
    }

    // ─── PREP FOR TEST 2 ────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 2 ===");
    pros::screen::set_pen(0xFF8800);
    uiPrint(TEXT_MEDIUM, 5, 28, "NEXT: Motor Vibration (HOLD ROBOT!)");
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    uiPrint(TEXT_SMALL, 5, 67, "  All 6 drive motors spin at FULL SPEED for 5s");
    uiPrint(TEXT_SMALL, 5, 82, "  Tests if motor EMI / vibration corrupts heading");
    uiPrint(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0xFF4444);
    uiPrint(TEXT_SMALL, 5, 115, "  >> HOLD the robot firmly  -OR-");
    uiPrint(TEXT_SMALL, 5, 130, "  >> LIFT it so wheels spin freely");
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 148, "  Keep holding until motors stop!");
    controller.print(0, 0, "HOLD ROBOT!");
    // Full-power test: never start on a timer. Someone must confirm they have the robot.
    bool skip = waitReadyOrSkip(172, "Robot held", 0);

    // ═════════════════════════════════════════════════════════════════
    // TEST 2: MOTOR VIBRATION (5 seconds)
    // ═════════════════════════════════════════════════════════════════
    if (skip) skipTest(1);
    rerun = !skip;
    while (rerun) {
        testRunCount[1]++;
        logEvent("TEST_START", "MotorVibration", "run_number", (double)testRunCount[1], true, 0,
                 "Starting motor vibration test");

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5, "Test 2: MOTOR VIBRATION (5s)");
        pros::screen::set_pen(0xFF4444);
        uiPrint(TEXT_SMALL, 5, 28, "HOLD ROBOT! Motors at full speed!");
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 46, "Measures heading drift from motor EMI/vibration.");
        uiPrint(TEXT_SMALL, 5, 61, "Healthy IMU drifts < 1.0 deg under motor load.");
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
                drawProgressBar(5, 82, 470, 10, pct, 0xFF8800, 0x333333);
                pros::screen::set_pen(0xFFFFFF);
                uiPrint(TEXT_SMALL, 5, 98,
                    "  %.1fs  Heading: %.3f  Drift: %.3f  MaxDev: %.3f     ",
                    (i + 1) * 0.1, h, diff, maxDeviation);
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
        testValues[1] = motorDrift;
        testMaxDev[1] = maxDeviation;

        logEvent("TEST_RESULT", "MotorVibration", "total_drift_deg", motorDrift, testPassed[1], 1.0, "");
        logEvent("TEST_RESULT", "MotorVibration", "max_deviation_deg", maxDeviation, maxDeviation < 1.0, 1.0, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "Motor drift: %.4f deg (threshold: <1.0)", motorDrift);
        snprintf(l1, sizeof(l1), "Max deviation during spin: %.4f deg", maxDeviation);
        snprintf(l2, sizeof(l2), "Drift rate under load: %.4f deg/s", motorDrift / 5.0);
        testDone[1] = true;
        rerun = showTestResult(1, testPassed[1], hl, l1, l2);
    }

    // ─── PREP FOR TEST 3 ────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 3 ===");
    pros::screen::set_pen(0x44CCFF);
    uiPrint(TEXT_MEDIUM, 5, 28, "NEXT: Drive Vibration Test (48\")");
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    uiPrint(TEXT_SMALL, 5, 67, "  Robot drives FORWARD 48 inches in a straight line");
    uiPrint(TEXT_SMALL, 5, 82, "  Checks if real driving vibration corrupts heading");
    uiPrint(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0x44CC44);
    uiPrint(TEXT_SMALL, 5, 115, "  >> Place robot on FLAT ground");
    uiPrint(TEXT_SMALL, 5, 130, "  >> CLEAR 6+ feet straight ahead");
    uiPrint(TEXT_SMALL, 5, 145, "  >> Step back - do NOT touch during drive");
    controller.print(0, 0, "Clear 6ft ahead");
    skip = waitReadyOrSkip(172, "Test 3", afterPush ? 0 : 60);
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

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5, "Test 3: DRIVE VIBRATION (48\")");
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 28, "STAND CLEAR - Robot driving forward!");
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 46, "Measures heading drift during real driving.");
        uiPrint(TEXT_SMALL, 5, 61, "Heading should stay near 0 deg over 48 inches.");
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
                drawProgressBar(5, 82, 470, 10, pct, 0x44CCFF, 0x333333);
                pros::screen::set_pen(0xFFFFFF);
                uiPrint(TEXT_SMALL, 5, 98,
                    "  Dist: %.1f\"  Heading: %.3f  Drift: %.3f  MaxDev: %.3f     ",
                    distTraveled, h, diff, maxDeviation);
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
        testValues[2] = driveDrift;
        testMaxDev[2] = maxDeviation;

        logEvent("TEST_RESULT", "DriveVibration", "total_drift_deg", driveDrift, testPassed[2], 2.0, "");
        logEvent("TEST_RESULT", "DriveVibration", "max_deviation_deg", maxDeviation, maxDeviation < 2.0, 2.0, "");
        logEvent("TEST_RESULT", "DriveVibration", "distance_traveled", finalPose.y,
                 std::fabs(finalPose.y - 48.0) < 5.0, 48.0, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "Drive drift: %.4f deg (threshold: <2.0)", driveDrift);
        snprintf(l1, sizeof(l1), "Max deviation during drive: %.4f deg", maxDeviation);
        snprintf(l2, sizeof(l2), "Distance traveled: %.1f\"  Final heading: %.3f",
                 finalPose.y, headingEnd);
        testDone[2] = true;
        rerun = showTestResult(2, testPassed[2], hl, l1, l2);

        // If re-running, drive back to start position
        if (rerun) {
            pros::screen::erase();
            pros::screen::set_pen(0xFF8800);
            uiPrint(TEXT_MEDIUM, 5, 100, "Returning to start position...");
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
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 4 ===");
    pros::screen::set_pen(0x4488FF);
    uiPrint(TEXT_MEDIUM, 5, 28, "NEXT: Turn Accuracy (360)");
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    uiPrint(TEXT_SMALL, 5, 67, "  Robot turns: 0->90->180->270->0 (PID controlled)");
    uiPrint(TEXT_SMALL, 5, 82, "  Checks each turn ends on target (needs tuned PID)");
    uiPrint(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0x44CC44);
    uiPrint(TEXT_SMALL, 5, 115, "  >> Place robot on FLAT ground");
    uiPrint(TEXT_SMALL, 5, 130, "  >> CLEAR the area (needs room to spin)");
    uiPrint(TEXT_SMALL, 5, 145, "  >> Step back - do NOT touch during spin");
    controller.print(0, 0, "Set robot down");
    skip = waitReadyOrSkip(172, "Test 4", afterPush ? 0 : 60);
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

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5, "Test 4: 360 ROTATION ACCURACY");
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 28, "STAND CLEAR - Robot turning!");
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 46, "Checks if IMU tracks rotations (~90/180/270/0 deg)");
        uiPrint(TEXT_SMALL, 5, 61, "Each waypoint should be within 5.0 deg.");
        controller.print(0, 0, "T4: Turning...");

        // Reset BOTH chassis frame AND raw IMU heading to sync them
        imu.set_heading(0);
        chassis.setPose(0, 0, 0);
        pros::delay(200);

        float targets[4] = {90, 180, 270, 0};
        double headings[4]; double errs[4];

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
            headings[s] = chassisHeading;
            errs[s] = std::fabs(chassisHeading - targets[s]);
            if (errs[s] > 180) errs[s] = 360 - errs[s];

            // Display green if within 5.0° (pass threshold), red if > 5.0°
            bool ok = errs[s] < 5.0;
            pros::screen::set_pen(ok ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            uiPrint(TEXT_SMALL, 5, 82 + s * 18,
                "  %3.0f -> %.1f (imu:%.1f)  err:%.2f  %lums  %s",
                targets[s], chassisHeading, rawIMU, errs[s],
                (unsigned long)(tAfter - tBefore), ok ? "OK" : "HIGH");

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

        h90 = headings[0]; h180 = headings[1]; h270 = headings[2]; h360 = headings[3];
        err90 = errs[0]; err180 = errs[1]; err270 = errs[2]; err360 = errs[3];

        testPassed[3] = 0;
        testMaxDev[3] = 0;
        for (int i = 0; i < 4; i++) if (errs[i] > testMaxDev[3]) testMaxDev[3] = errs[i];
        // PASS: Worst waypoint within 5° (IMU can track rotations with default PID)
        testPassed[3] = testMaxDev[3] < 5.0;
        testValues[3] = testMaxDev[3];

        logEvent("TEST_RESULT", "360Rotation", "max_waypoint_err", testMaxDev[3],
                 testPassed[3], 5.0, "");
        logEvent("TEST_RESULT", "360Rotation", "return_err", err360, true, 0, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "Worst waypoint error: %.2f deg (threshold: <5.0)", testMaxDev[3]);
        snprintf(l1, sizeof(l1), "Waypoint errors: 90:%.1f  180:%.1f  270:%.1f  0:%.1f",
                 err90, err180, err270, err360);
        snprintf(l2, sizeof(l2), "Worst waypoint error: %.2f deg", testMaxDev[3]);
        testDone[3] = true;
        rerun = showTestResult(3, testPassed[3], hl, l1, l2);
    }

    // ─── PREP FOR TEST 5 ────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 5 (FINAL) ===");
    pros::screen::set_pen(0xFF44FF);
    uiPrint(TEXT_MEDIUM, 5, 28, "NEXT: 3x Rotation Consistency");
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    uiPrint(TEXT_SMALL, 5, 67, "  Robot spins 3 complete 360-degree rotations");
    uiPrint(TEXT_SMALL, 5, 82, "  Then YOU line it up again to check the IMU");
    uiPrint(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0x44CC44);
    uiPrint(TEXT_SMALL, 5, 115, "  >> Keep area CLEAR around robot");
    uiPrint(TEXT_SMALL, 5, 130, "  >> Line the robot up with a TAPE LINE");
    uiPrint(TEXT_SMALL, 5, 145, "  >> Do NOT touch until complete");
    controller.print(0, 0, "Last test next");
    // The IMU can't check itself, so a person lines the robot up with a tape line
    // before and after the spins. Never on a timer: a missed line-up means a wrong result.
    auto waitForPerson = [&](const char* ctrlMsg) {
        drainTouch();
        drawButton(btnReadyWelcome);
        controller.print(1, 0, "%s", ctrlMsg);
        while (!buttonHit(btnReadyWelcome) && !controller.get_digital_new_press(DIGITAL_A)) {
            pros::delay(50);
        }
        drainTouch();
        pros::delay(300);
    };
    skip = waitReadyOrSkip(172, "On the line", 0);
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

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5, "Test 5: 3x ROTATION CONSISTENCY");
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 28, "STAND CLEAR - Robot spinning 3 full rotations!");
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 46, "Measures accumulated error over 3 full spins.");
        uiPrint(TEXT_SMALL, 5, 61, "Then you line the robot up again to check the IMU.");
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
            rotationErrors[rot] = err;

            // Display green if within 5.0° (reasonable per-rotation error), red if > 5.0°
            bool rotOk = err < 5.0;
            pros::screen::set_pen(rotOk ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            uiPrint(TEXT_SMALL, 5, 82 + rot * 20,
                "  Rotation %d: heading=%.1f  err=%.2f  %s",
                rot + 1, hEnd, err, rotOk ? "OK" : "HIGH");

            char label[32];
            snprintf(label, sizeof(label), "rotation_%d_err", rot + 1);
            logEvent("TEST_DATA", "Consistency", label, err, rotOk, 5.0, "");

            // Show progress bar for 3 rotations
            drawProgressBar(5, 148, 470, 8, ((rot + 1) * 100) / 3, 0xFF44FF, 0x333333);
        }

        if (skipButton.pressed()) {
            skipTest(4);
            break;
        }

        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 162, "Line the robot up with the SAME tape line,");
        uiPrint(TEXT_SMALL, 5, 177, "facing the same way. Then READY or A.");
        controller.print(0, 0, "Line up again");
        waitForPerson("On line? A=Done");

        // The robot now really faces where it started, so any heading left is IMU error
        totalAccumulated = std::fabs(std::remainder(imu.get_heading(), 360.0));
        // PASS: IMU error < 12° over 3 rotations (~4°/rotation average)
        testPassed[4] = totalAccumulated < 12.0;
        testValues[4] = totalAccumulated;

        logEvent("TEST_RESULT", "Consistency", "accumulated_err", totalAccumulated,
                 testPassed[4], 12.0, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "IMU error vs tape line: %.2f deg (threshold: <12.0)", totalAccumulated);
        snprintf(l1, sizeof(l1), "Turn settling: R1=%.2f  R2=%.2f  R3=%.2f",
                 rotationErrors[0], rotationErrors[1], rotationErrors[2]);
        snprintf(l2, sizeof(l2), "That is about %.2f deg per full rotation", totalAccumulated / 3.0);
        testDone[4] = true;
        rerun = showTestResult(4, testPassed[4], hl, l1, l2);
    }

    // ═════════════════════════════════════════════════════════════════
    // INTERACTIVE FINAL SUMMARY
    // ═════════════════════════════════════════════════════════════════
    int passed = (int)testPassed[0] + (int)testPassed[1] + (int)testPassed[2] + (int)testPassed[3] + (int)testPassed[4];

    int skippedTests = 0;
    for (int i = 0; i < 5; i++) if (!testDone[i]) skippedTests++;
    auto failed = [&](int i) { return testDone[i] && !testPassed[i]; };

    pros::screen::erase();
    pros::screen::set_pen(passed == 5 ? (uint32_t)0x44CC44 : (uint32_t)0xFF8800);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== IMU VALIDATION: %d/5 PASSED ===", passed);

    // Color-coded result for each test
    for (int i = 0; i < 5; i++) {
        pros::screen::set_pen(!testDone[i] ? (uint32_t)0xAAAAAA
                              : testPassed[i] ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        char valStr[32];
        if (!testDone[i]) snprintf(valStr, sizeof(valStr), "not measured");
        else if (i == 0) snprintf(valStr, sizeof(valStr), "drift=%.3f", testValues[i]);
        else if (i == 1) snprintf(valStr, sizeof(valStr), "drift=%.3f", testValues[i]);
        else if (i == 2) snprintf(valStr, sizeof(valStr), "drift=%.3f", testValues[i]);
        else if (i == 3) snprintf(valStr, sizeof(valStr), "err=%.2f", testValues[i]);
        else snprintf(valStr, sizeof(valStr), "sum=%.2f", testValues[i]);

        uiPrint(TEXT_SMALL, 5, 28 + i * 15,
            "  %s T%d: %-18s %s  (%dx)",
            !testDone[i] ? "SKIP" : testPassed[i] ? "PASS" : "FAIL", i + 1, testNames[i], valStr, testRunCount[i]);
    }

    // Overall assessment
    pros::screen::set_pen(0xFFFFFF);
    int totalRuns = testRunCount[0] + testRunCount[1] + testRunCount[2] + testRunCount[3] + testRunCount[4];
    uiPrint(TEXT_SMALL, 5, 103, "Total test runs: %d (across 5 tests)", totalRuns);

    // Insight-based recommendations
    pros::screen::set_pen(0xFFFF00);
    int recY = 118;
    if (passed == 5) {
        uiPrint(TEXT_SMALL, 5, recY, "IMU placement: EXCELLENT. Ready for competition.");
        logEvent("INSIGHT", "Summary", "overall", (double)passed, true, 5, "All tests passed");
    } else if (passed + skippedTests == 5) {
        uiPrint(TEXT_SMALL, 5, recY, "No failures, but %d of 5 tests were skipped.", skippedTests);
        logEvent("INSIGHT", "Summary", "overall", (double)passed, true, 5, "No failures, some tests skipped");
    } else {
        uiPrint(TEXT_SMALL, 5, recY, "RECOMMENDATIONS:");
        recY += TEXT_SMALL_H;
        if (failed(0)) {
            uiPrint(TEXT_SMALL, 5, recY, "  - Static drift: check level surface, vibration isolation");
            recY += TEXT_SMALL_H;
            logEvent("RECOMMENDATION", "StaticDrift", "action", staticDrift, false, 0.5,
                     "Check mounting level and vibration isolation");
        }
        if (failed(1)) {
            uiPrint(TEXT_SMALL, 5, recY, "  - Motor EMI: relocate IMU further from motors");
            recY += TEXT_SMALL_H;
            logEvent("RECOMMENDATION", "MotorVibration", "action", motorDrift, false, 1.0,
                     "Move IMU away from drive motors or add shielding");
        }
        if (failed(2)) {
            uiPrint(TEXT_SMALL, 5, recY, "  - Drive vibration: improve IMU mount rigidity");
            recY += TEXT_SMALL_H;
            logEvent("RECOMMENDATION", "DriveVibration", "action", driveDrift, false, 2.0,
                     "IMU drifts under real driving - check mount and dampening");
        }
        if (failed(3)) {
            uiPrint(TEXT_SMALL, 5, recY, "  - Turns: tune the angular PID");
            recY += TEXT_SMALL_H;
            logEvent("RECOMMENDATION", "360Rotation", "action", err360, false, 5.0,
                     "Turns end off target - tune the angular PID");
        }
        if (failed(4)) {
            uiPrint(TEXT_SMALL, 5, recY, "  - 3x Rotation: re-check line-up, then IMU mount");
            recY += TEXT_SMALL_H;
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

    // Display log file location at fixed bottom position to avoid overlap
    pros::screen::set_pen(0x888888);
    uiPrint(TEXT_SMALL, 5, 207, "Full log: /usd/imu_validation.csv");

    controller.print(0, 0, "IMU: %d/5 %s", passed, passed == 5 ? "GOOD" : "CHECK");
    controller.print(1, 0, "See brain screen");

    if (vf) fclose(vf);
}
