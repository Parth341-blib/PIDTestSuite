#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"

inline void angularPIDTuning() {
    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 500);
    pros::delay(2000);
    chassis.turnToHeading(180, 500);
    pros::delay(2000);
    chassis.turnToHeading(270, 500);
    pros::delay(2000);
    chassis.turnToHeading(0, 500);
    pros::delay(2000);
}

// ═══════════════════════════════════════════════════════════════════════
// GUIDED ANGULAR PID TUNING (Interactive)
// ═══════════════════════════════════════════════════════════════════════
//
// PURPOSE:
//   Interactively tunes angular PID by letting the operator observe
//   the robot's turn behavior, then select an observation on the
//   V5 brain TOUCHSCREEN.  The code auto-adjusts kP/kD based on
//   the selection and immediately re-runs the test round.
//
// HOW IT WORKS:
//   1. Starts with current kP and kD from angular_controller.
//   2. Runs a 7-turn test (45/135/90/270/180/330/0).
//   3. Shows 7 touchscreen buttons with observations:
//        [1] Overshoots     [2] Undershoots    [3] Oscillates
//        [4] Too Slow       [5] Too Aggressive  [6] Looks Good!
//        [7] EXIT
//   4. After the operator taps a button (or auto-classification accepted),
//      the code adjusts the PID and re-runs.
//   5. Repeats until operator selects "Looks Good!" or 10 rounds.
// ═══════════════════════════════════════════════════════════════════════

inline void guidedAngularPIDTuning() {
    // Working copies of PID values (start from current settings)
    double workingKP = angular_controller.kP;
    double workingKD = angular_controller.kD;
    double startKP = workingKP;
    double startKD = workingKD;
    
    // --- Constants ---
    constexpr int MAX_ROUNDS = 10;
    constexpr int NUM_TURNS = 7;
    
    // --- Session-level convergence tracking (NEW) ---
    double roundErrorHistory[MAX_ROUNDS] = {};      // Store avg error per round
    int roundOvershootHistory[MAX_ROUNDS] = {};     // Store overshoot count per round
    
    // --- Placeholder for log file (will be opened after user input) ---
    FILE* af = nullptr;
    char mainLogFilename[128] = {};
    bool logFileOpened = false;
    
    // --- Individual trajectory files (one per turn) ---
    FILE* trajFiles[NUM_TURNS] = {};  // One file per turn
    char trajFilenames[NUM_TURNS][96] = {};  // Store filenames for logging
    
    auto openTrajFile = [&](int round, int turnIdx, double kP, double kD) {
        char filename[96];
        snprintf(filename, sizeof(filename), "/usd/angular_round%d_test%d_kp%.1f_kd%.1f.txt", 
                 round, turnIdx + 1, kP, kD);
        trajFiles[turnIdx] = fopen(filename, "w");
        snprintf(trajFilenames[turnIdx], sizeof(trajFilenames[turnIdx]), "%s", filename);
    };
    
    auto closeTrajFile = [&](int turnIdx) {
        if (trajFiles[turnIdx]) {
            fflush(trajFiles[turnIdx]);
            fclose(trajFiles[turnIdx]);
            trajFiles[turnIdx] = nullptr;
        }
    };
    
    auto logTrajPoint = [&](int turnIdx, double x, double y) {
        if (turnIdx >= 0 && turnIdx < NUM_TURNS && trajFiles[turnIdx]) {
            fprintf(trajFiles[turnIdx], "%.2f,%.2f\n", x, y);
            fflush(trajFiles[turnIdx]);  // Ensure data written to storage
        }
    };
    
    auto logEvent = [&](const char* eventType, int round, double kP, double kD,
                        int step, double target, double actual, double err,
                        const char* detail) {
        if (af) {
            fprintf(af, "%lu,%s,%d,%.4f,%.4f,%d,%.2f,%.2f,%.4f,%s\n",
                    (unsigned long)pros::millis(), eventType, round,
                    kP, kD, step, target, actual, err, detail);
            fflush(af);
        }
    };

    // Lambda to open log file with current working values (called after user input)
    auto openLogFile = [&]() {
        if (!logFileOpened) {
            snprintf(mainLogFilename, sizeof(mainLogFilename), "/usd/angular_pid_tune_kp%.1f_kd%.1f.csv", workingKP, workingKD);
            af = fopen(mainLogFilename, "w");
            if (af) {
                fprintf(af, "timestamp_ms,event_type,round,kP,kD,step,target_deg,actual_deg,error_deg,detail\n");
                fflush(af);
                logFileOpened = true;
            }
        }
    };

    {
        int battMv = pros::battery::get_voltage();
        int battPct = pros::battery::get_capacity();
        double maxMotorTemp = std::max({L1.get_temperature(), L2.get_temperature(), L3.get_temperature(),
                                        R1.get_temperature(), R2.get_temperature(), R3.get_temperature()});
        char startDetail[128];
        snprintf(startDetail, sizeof(startDetail),
                 "Batt=%dmV %d%% | MotorTemp=%.1f°C | kP=%.2f kD=%.2f",
                 battMv, battPct, maxMotorTemp, workingKP, workingKD);
        logEvent("SESSION_START", 0, workingKP, workingKD, 0, 0, 0, 0, startDetail);
    }

    // Proportional step sizing based on error magnitude
    auto angKpStep = [](double avgErr) -> double {
        if (avgErr < 1.5) return 0.15;
        if (avgErr < 3.0) return 0.25 + (avgErr - 1.5) * 0.10;
        if (avgErr < 6.0) return 0.40 + (avgErr - 3.0) * 0.10;
        return 0.70 + std::min((avgErr - 6.0) * 0.05, 0.30);
    };
    auto angKdStep = [](double avgErr) -> double {
        if (avgErr < 1.5) return 0.5;
        if (avgErr < 3.0) return 1.0 + (avgErr - 1.5) * 0.33;
        if (avgErr < 6.0) return 1.5 + (avgErr - 3.0) * 0.50;
        return 3.0 + std::min((avgErr - 6.0) * 0.25, 1.0);
    };
    constexpr int NUM_BUTTONS = 7;

    // History tracking for pattern analysis
    int choiceHistory[MAX_ROUNDS] = {};
    double avgErrHistory[MAX_ROUNDS] = {};
    double maxErrHistory[MAX_ROUNDS] = {};
    double kpHistory[MAX_ROUNDS] = {};
    double kdHistory[MAX_ROUNDS] = {};
    int totalRounds = 0;
    int choiceCounts[NUM_BUTTONS] = {};
    
    // Best round tracking (for Tier 3 improved logic)
    int bestRoundFound = 0;
    double bestErrorFound = 999.0;
    double bestKPFound = workingKP;
    double bestKDFound = workingKD;
    const char* choiceNames[NUM_BUTTONS] = {
        "OVERSHOOT", "UNDERSHOOT", "OSCILLATES",
        "TOO_SLOW", "TOO_AGGRESSIVE", "LOOKS_GOOD", "EXIT"
    };

    UIButton buttons[NUM_BUTTONS] = {
        {  5, 150, 158, 190, 0xFF4444, "1. OVER-",      "   SHOOT"     },
        {163, 150, 316, 190, 0x4488FF, "2. UNDER-",     "   SHOOT"     },
        {321, 150, 475, 190, 0xFF8800, "3. OSCIL-",     "   LATES"     },
        {  5, 195, 158, 235, 0xBB88FF, "4. TOO",        "   SLOW"      },
        {163, 195, 316, 235, 0xFF4488, "5. TOO",        "   AGGRO"     },
        {321, 195, 410, 235, 0x44CC44, "6. LOOKS",      "   GOOD!"     },
        {415, 195, 475, 235, 0x888888, "EXIT",          ""             },
    };

    auto applyPID = [&]() {
        // Update the LIVE PID controller exposed by LemLib
        // Uses the setGains() method added to LemLib PID class
        // This updates the protected kP, kI, kD members at runtime
        setPIDGains(chassis.angularPID, angular_controller, workingKP, 0, workingKD);
        
        // Also update the original angular_controller for reference
        angular_controller.kP = workingKP;
        angular_controller.kD = workingKD;
    };

    // Per-turn classification data
    int turnVotes[7] = {};
    double roundPeakOvershoot = 0;
    int roundOvershootTurns = 0;
    int roundOscillatingTurns = 0;  // NEW: Count of turns classified as OSCILLATES
    int roundTotalOvershoots = 0;   // NEW: Sum of all overshoot counts (total heading crossings)
    int roundTimeoutCount = 0;

    auto runTurnRound = [&](int round, double& outAvgErr, double& outMaxErr) {
        constexpr int NUM_TURNS = 7;
        float targets[NUM_TURNS] = {45, 135, 90, 270, 180, 330, 0};
        const char* turnDescs[NUM_TURNS] = {
            "Turn to 45 deg (small)",
            "Turn to 135 deg (odd angle)",
            "Turn to 90 deg (quarter)",
            "Turn to 270 deg (3/4 spin)",
            "Turn to 180 deg (half spin)",
            "Turn to 330 deg (near full)",
            "Turn to 0 deg (full circle)"
        };
        double errors[NUM_TURNS] = {};

        // Log round start with current PID values
        logEvent("ROUND_START", round, workingKP, workingKD, 0, 0, 0, 0,
                 "Starting 7-turn test (sequential)");

        chassis.setPose(0, 0, 0);
        pros::delay(200);

        for (int s = 0; s < NUM_TURNS; s++) {
            pros::screen::erase();
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 5,
                "Round %d  Turn %d/%d   kP=%.2f  kD=%.2f",
                round, s + 1, NUM_TURNS, workingKP, workingKD);
            pros::screen::print(TEXT_SMALL, 5, 30,
                "Running: %s", turnDescs[s]);
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 48,
                "Sampling IMU during turn...");
            controller.print(0, 0, "R%d T%d/%d", round, s + 1, NUM_TURNS);
            controller.print(1, 0, "%s", turnDescs[s]);
            
            // Open trajectory file for this turn (with round and kP/kD to avoid overwriting)
            openTrajFile(round, s, workingKP, workingKD);

            // ASYNC TURN WITH IMU TRAJECTORY SAMPLING
            float startHeading = chassis.getPose().theta;
            float targetHeading = targets[s];
            float angularDist = targetHeading - startHeading;
            if (angularDist > 180) angularDist -= 360;
            if (angularDist < -180) angularDist += 360;
            float direction = (angularDist >= 0) ? 1.0f : -1.0f;

            constexpr int MAX_SAMPLES = 225;
            float headingSamples[MAX_SAMPLES];
            int numSamples = 0;
            int overshootCount = 0;
            float peakOvershoot = 0;
            bool wasOverTarget = false;
            float peakVelocity = 0;

            uint32_t tBefore = pros::millis();
            chassis.turnToHeading(targets[s], 4000, {}, true);

            // Stop once LemLib reports the turn is over, but keep sampling for
            // another 300 ms so any coasting past the target is still seen.
            uint32_t finishedAt = 0;
            while (pros::millis() - tBefore < 4500 && numSamples < MAX_SAMPLES) {
                uint32_t now = pros::millis();
                if (finishedAt == 0 && now - tBefore > 50 && !chassis.isInMotion()) finishedAt = now;
                if (finishedAt != 0 && now - finishedAt >= 300) break;

                float h = chassis.getPose().theta;
                headingSamples[numSamples] = h;
                
                // Log x,y trajectory point during turn
                lemlib::Pose p = chassis.getPose();
                logTrajPoint(s, p.x, p.y);

                float errFromTarget = h - targetHeading;
                if (errFromTarget > 180) errFromTarget -= 360;
                if (errFromTarget < -180) errFromTarget += 360;

                bool overTarget = (direction > 0) ? (errFromTarget > 1.0f) : (errFromTarget < -1.0f);
                // On a ~180 degree turn the error can wrap sign at the start; that is not overshoot
                if (std::fabs(errFromTarget) > 90.0f) overTarget = false;
                if (overTarget) {
                    if (!wasOverTarget) overshootCount++;
                    // Keep updating while past the target so this is the true peak
                    float mag = std::fabs(errFromTarget);
                    if (mag > peakOvershoot) peakOvershoot = mag;
                }
                wasOverTarget = overTarget;

                if (numSamples > 0) {
                    float dTheta = h - headingSamples[numSamples - 1];
                    if (dTheta > 180) dTheta -= 360;
                    if (dTheta < -180) dTheta += 360;
                    float vel = std::fabs(dTheta) / 0.020f;
                    if (vel > peakVelocity) peakVelocity = vel;
                }

                numSamples++;
                pros::delay(20);
            }
            chassis.cancelMotion();

            uint32_t tAfter = (finishedAt != 0) ? finishedAt : pros::millis();
            lemlib::Pose p = chassis.getPose();
            double err = std::fabs(std::remainder(p.theta - targets[s], 360.0));
            errors[s] = err;

            uint32_t elapsed = tAfter - tBefore;
            bool timedOut = elapsed >= 4000;

            // AUTO-CLASSIFY THIS TURN (IMPROVED: Stricter thresholds)
            int classification = 5;
            const char* classLabel = "GOOD";

            if (overshootCount >= 2) {
                // 2+ overshoots = oscillation problem
                classification = 2;
                classLabel = "OSCILLATES";
            } else if (overshootCount == 1 && err < 1.0 && peakOvershoot < 5.0) {
                // Single small overshoot, very low error - IMPROVED: stricter thresholds
                classification = 5;
                classLabel = "GOOD (minor overshoot)";
            } else if (overshootCount == 1 && (err >= 1.0 || peakOvershoot >= 5.0)) {
                // Single overshoot but significant - IMPROVED: lower threshold
                classification = 0;
                classLabel = "OVERSHOOT";
            } else if (err > 5.0 && timedOut) {
                // High error + timeout = undershoot/slow
                if (peakVelocity < 100.0) {
                    classification = 3;
                    classLabel = "TOO_SLOW";
                } else {
                    classification = 1;
                    classLabel = "UNDERSHOOT";
                }
            } else if (err > 2.0) {
                // Moderate error
                classification = 1;
                classLabel = "UNDERSHOOT";
            } else if (err > 1.0) {
                // Borderline error - NEW: Better granularity
                classification = 4;
                classLabel = "BORDERLINE";
            } else if (peakVelocity > 800.0 && err < 1.0) {
                // Very aggressive but accurate
                classification = 4;
                classLabel = "AGGRESSIVE";
            } else {
                // Low error, no issues
                classification = 5;
                classLabel = "GOOD";
            }

            turnVotes[s] = classification;

            // NEW: Track oscillating turns AND total overshoot severity
            if (classification == 2) {
                roundOscillatingTurns++;
                roundTotalOvershoots += overshootCount;  // Sum of actual heading crossings
            }

            if (overshootCount > 0) {
                roundOvershootTurns++;
                if (peakOvershoot > roundPeakOvershoot) roundPeakOvershoot = peakOvershoot;
            }
            if (timedOut) roundTimeoutCount++;

            pros::screen::set_pen(err < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 68,
                "  %.0f->%.1f  err:%.1f  ovr:%d  pk:%.0f  %s",
                targets[s], p.theta, err, overshootCount, peakOvershoot, classLabel);

            char detail[160];
            snprintf(detail, sizeof(detail), "%s settle=%lums overshoot=%d peak=%.1f peakVel=%.0f class=%s traj=%s",
                     timedOut ? "TIMEOUT" : "SETTLED", (unsigned long)elapsed,
                     overshootCount, peakOvershoot, peakVelocity, classLabel, trajFilenames[s]);
            logEvent("TURN", round, workingKP, workingKD, s + 1,
                     targets[s], p.theta, err, detail);

            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 88,
                "Turn %d/%d: err=%.1f  [%s]",
                s + 1, NUM_TURNS, err, classLabel);
            pros::screen::print(TEXT_SMALL, 5, 105,
                "Overshoot: %d crossings, peak %.1f deg, vel %.0f d/s",
                overshootCount, peakOvershoot, peakVelocity);
            
            // Close trajectory file for this turn
            closeTrajFile(s);

            if (s < NUM_TURNS - 1) {
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_SMALL, 5, 128,
                    "NEXT: %s", turnDescs[s + 1]);
                pros::screen::set_pen(0xAAAAAA);
                pros::screen::print(TEXT_SMALL, 5, 146,
                    "Hands OFF! Next turn in 10s (tap to skip)");
                controller.print(0, 0, "Next: %s", turnDescs[s + 1]);

                drainTouch();
                bool skipped = false;
                for (int sec = 10; sec > 0 && !skipped; sec--) {
                    pros::screen::set_pen(0xFFFFFF);
                    pros::screen::print(TEXT_SMALL, 5, 164,
                        "Next in %d s...   ", sec);
                    controller.print(1, 0, "Next in %ds (tap skip)", sec);
                    for (int tick = 0; tick < 20 && !skipped; tick++) {
                        pros::screen_touch_status_s_t t = pros::screen::touch_status();
                        if (t.touch_status == pros::E_TOUCH_PRESSED) {
                            skipped = true;
                        }
                        pros::delay(50);
                    }
                }
            }
        }

        double totalErr = 0;
        outMaxErr = 0;
        for (int i = 0; i < NUM_TURNS; i++) {
            totalErr += errors[i];
            if (errors[i] > outMaxErr) outMaxErr = errors[i];
        }
        outAvgErr = totalErr / NUM_TURNS;

        char summary[80];
        snprintf(summary, sizeof(summary), "avg=%.2f max=%.2f %s",
                 outAvgErr, outMaxErr, outMaxErr < 2.0 ? "PASS" : "NEEDS_TUNING");
        logEvent("ROUND_SUMMARY", round, workingKP, workingKD, 0,
                 0, 0, outAvgErr, summary);
    };

    // ─── INITIAL COUNTDOWN ──────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== ANGULAR (TURNING) PID TUNING ===");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 28, "This tool helps the robot turn more accurately.");
    pros::screen::print(TEXT_SMALL, 5, 43, "HOW IT WORKS:");
    pros::screen::print(TEXT_SMALL, 5, 56, "  1. Place robot on FLAT ground with room to SPIN");
    pros::screen::print(TEXT_SMALL, 5, 69, "  2. Mark the spot with tape (you'll reset here)");
    pros::screen::print(TEXT_SMALL, 5, 82, "  3. Robot runs 7 turns: 45,135,90,270,180,330,0");
    pros::screen::print(TEXT_SMALL, 5, 95, "  4. IMU auto-detects overshoot/undershoot/oscillation");
    pros::screen::print(TEXT_SMALL, 5, 108, "  5. You can override auto-detect or let it decide");
    pros::screen::print(TEXT_SMALL, 5, 121, "  6. Robot spins in place - no repositioning needed!");
    pros::screen::set_pen(0xFFFF00);
    pros::screen::print(TEXT_SMALL, 5, 136, "  Hands OFF during turns! Don't touch the robot.");
    controller.print(0, 0, "Angular PID Tune");

    drainTouch();
    
    // READY button with controller support
    UIButton btnReadyAngular = {340, 200, 475, 235, 0x44CC44, "READY", ""};
    
    bool ready = false;
    int countdownSec = 30;
    int lastCountdownSec = -1;  // Track previous value to detect changes
    uint32_t countdownStartTime = pros::millis();
    
    while (!ready && countdownSec > 0) {
        uint32_t elapsedMs = pros::millis() - countdownStartTime;
        countdownSec = 30 - (elapsedMs / 1000);
        
        // Redraw when countdown value changes (every second)
        if (countdownSec != lastCountdownSec) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 160, "Starting in %d s...    ", countdownSec);
            drawButton(btnReadyAngular);
            
            // Highlight READY button with thick white border
            pros::screen::set_pen(0xFFFFFF);
            for (int i = 0; i < 5; i++) {
                pros::screen::draw_rect(btnReadyAngular.x0 - 5 + i, btnReadyAngular.y0 - 5 + i,
                                       btnReadyAngular.x1 + 5 - i, btnReadyAngular.y1 + 5 - i);
            }
            
            // Help text
            pros::screen::set_pen(0x888888);
            pros::screen::print(TEXT_SMALL, 5, 175, "A=Ready | B=Cancel");
            
            lastCountdownSec = countdownSec;
        }
        
        controller.print(1, 0, "Start in %ds | A=Ready | B=Cancel", countdownSec);
        
        // Handle A button (READY)
        if (controller.get_digital_new_press(DIGITAL_A)) {
            ready = true;
            pros::delay(300);
            break;
        }
        
        // Handle B button (Cancel - exit angular tuning)
        if (controller.get_digital_new_press(DIGITAL_B)) {
            ready = false;
            drainTouch();
            return;  // Exit angular tuning entirely
        }
        
        // Handle touchscreen tap on READY button
        if (buttonHit(btnReadyAngular)) {
            drainTouch();
            ready = true;
            pros::delay(300);
            break;
        }

        pros::delay(50);
    }
    
    // If countdown finished without user input, auto-start
    if (!ready && countdownSec <= 0) {
        ready = true;
    }

    // ─── INTERACTIVE PID VALUE INPUT ────────────────────────────────
    // Allow user to set custom kP/kD values for this tuning session
    {
        int selectedRow = 0, selectedCol = 0;
        uint32_t lastNavTime = 0;
        bool pidInputComplete = false;
        bool screenDirty = true;
        
        while (!pidInputComplete) {
            UIButton btnEditKP = {10, 75, 230, 110, 0x44CCFF, "EDIT", "kP"};
            UIButton btnEditKD = {250, 75, 470, 110, 0xFFCC44, "EDIT", "kD"};
            UIButton btnConfirm = {10, 120, 230, 155, 0x44CC44, "START", "TUNING"};
            UIButton btnCancel = {250, 120, 470, 155, 0xFF4444, "SKIP/USE", "DEFAULTS"};
            
            if (screenDirty) {
                pros::screen::erase();
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_MEDIUM, 5, 5, "=== ANGULAR PID INPUT ===");
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 23, "Set kP and kD for this session:");
                pros::screen::set_pen(0x44CCFF);
                pros::screen::print(TEXT_SMALL, 5, 38, "kP = %.2f", workingKP);
                pros::screen::set_pen(0xFFCC44);
                pros::screen::print(TEXT_SMALL, 5, 52, "kD = %.2f", workingKD);
                
                drawButton(btnEditKP);
                drawButton(btnEditKD);
                drawButton(btnConfirm);
                drawButton(btnCancel);
                
                // Highlight selected button with thick white border
                uint32_t highlightColor = 0xFFFFFF;
                if (selectedRow == 0 && selectedCol == 0) {
                    pros::screen::set_pen(highlightColor);
                    for (int i = 0; i < 5; i++) {
                        pros::screen::draw_rect(btnEditKP.x0 - 5 + i, btnEditKP.y0 - 5 + i, 
                                               btnEditKP.x1 + 5 - i, btnEditKP.y1 + 5 - i);
                    }
                } else if (selectedRow == 0 && selectedCol == 1) {
                    pros::screen::set_pen(highlightColor);
                    for (int i = 0; i < 5; i++) {
                        pros::screen::draw_rect(btnEditKD.x0 - 5 + i, btnEditKD.y0 - 5 + i, 
                                               btnEditKD.x1 + 5 - i, btnEditKD.y1 + 5 - i);
                    }
                } else if (selectedRow == 1 && selectedCol == 0) {
                    pros::screen::set_pen(highlightColor);
                    for (int i = 0; i < 5; i++) {
                        pros::screen::draw_rect(btnConfirm.x0 - 5 + i, btnConfirm.y0 - 5 + i, 
                                               btnConfirm.x1 + 5 - i, btnConfirm.y1 + 5 - i);
                    }
                } else {
                    pros::screen::set_pen(highlightColor);
                    for (int i = 0; i < 5; i++) {
                        pros::screen::draw_rect(btnCancel.x0 - 5 + i, btnCancel.y0 - 5 + i, 
                                               btnCancel.x1 + 5 - i, btnCancel.y1 + 5 - i);
                    }
                }
                
                pros::screen::set_pen(0xAAAAAA);
                pros::screen::print(TEXT_SMALL, 5, 165, "U/D/L/R=Navigate | A=Edit | X=Skip | B=Back");
                
                screenDirty = false;
            }
            
            controller.print(0, 0, "Angular PID Input");
            controller.print(1, 0, "[%d,%d] A=Edit X=Skip B=Back", selectedRow, selectedCol);
            
            uint32_t now = pros::millis();
            if (now - lastNavTime > 120) {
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
            
            if (controller.get_digital_new_press(DIGITAL_A)) {
                if (selectedRow == 0 && selectedCol == 0) {
                    // Edit kP
                    double oldKP = workingKP;
                    if (inputDecimal("Angular kP", 0.5, 10.0, workingKP)) {
                        // Log kP update and return to menu
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kP updated: %.2f (was %.2f)",
                                 workingKP, oldKP);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    pros::delay(500);  // Extended delay after inputDecimal returns
                    screenDirty = true;
                } else if (selectedRow == 0 && selectedCol == 1) {
                    // Edit kD
                    double oldKD = workingKD;
                    if (inputDecimal("Angular kD", 2.0, 30.0, workingKD)) {
                        // Log kD update and return to menu
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kD updated: %.2f (was %.2f)",
                                 workingKD, oldKD);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    pros::delay(500);  // Extended delay after inputDecimal returns
                    screenDirty = true;
                } else if (selectedRow == 1 && selectedCol == 0) {
                    pidInputComplete = true;
                    drainTouch();
                    drainController();
                } else if (selectedRow == 1 && selectedCol == 1) {
                    pidInputComplete = true;
                    drainTouch();
                }
            }
            
            if (controller.get_digital_new_press(DIGITAL_X)) {
                // Skip and use default values
                workingKP = startKP;
                workingKD = startKD;
                char msg[256];
                snprintf(msg, sizeof(msg),
                         "Skipped input - using defaults: kP=%.2f, kD=%.2f",
                         workingKP, workingKD);
                logEvent("ACTION_TAKEN", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                pidInputComplete = true;
                drainTouch();
            }
            
            if (controller.get_digital_new_press(DIGITAL_B)) {
                pidInputComplete = true;
                drainTouch();
            }
            
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status == pros::E_TOUCH_PRESSED) {
                UIButton btnEditKP = {10, 75, 230, 110, 0x44CCFF, "EDIT", "kP"};
                UIButton btnEditKD = {250, 75, 470, 110, 0xFFCC44, "EDIT", "kD"};
                UIButton btnConfirm = {10, 120, 230, 155, 0x44CC44, "START", "TUNING"};
                UIButton btnCancel = {250, 120, 470, 155, 0xFF4444, "SKIP/USE", "DEFAULTS"};
                
                if (t.x >= btnEditKP.x0 && t.x <= btnEditKP.x1 && t.y >= btnEditKP.y0 && t.y <= btnEditKP.y1) {
                    // Edit kP via touchscreen
                    double oldKP = workingKP;
                    if (inputDecimal("Angular kP", 0.5, 10.0, workingKP)) {
                        // Log kP update and return to menu
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kP updated: %.2f (was %.2f)",
                                 workingKP, oldKP);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    screenDirty = true;
                    drainTouch();
                } else if (t.x >= btnEditKD.x0 && t.x <= btnEditKD.x1 && t.y >= btnEditKD.y0 && t.y <= btnEditKD.y1) {
                    // Edit kD via touchscreen
                    double oldKD = workingKD;
                    if (inputDecimal("Angular kD", 2.0, 30.0, workingKD)) {
                        // Log kD update and return to menu
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kD updated: %.2f (was %.2f)",
                                 workingKD, oldKD);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    screenDirty = true;
                    drainTouch();
                } else if (t.x >= btnConfirm.x0 && t.x <= btnConfirm.x1 && t.y >= btnConfirm.y0 && t.y <= btnConfirm.y1) {
                    // START TUNING - proceed with current values
                    pidInputComplete = true;
                    drainTouch();
                } else if (t.x >= btnCancel.x0 && t.x <= btnCancel.x1 && t.y >= btnCancel.y0 && t.y <= btnCancel.y1) {
                    // Skip and use default values
                    workingKP = startKP;
                    workingKD = startKD;
                    char msg[256];
                    snprintf(msg, sizeof(msg),
                             "Skipped input - using defaults: kP=%.2f, kD=%.2f",
                             workingKP, workingKD);
                    logEvent("ACTION_TAKEN", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    pidInputComplete = true;
                    drainTouch();
                }
            }
            
            pros::delay(30);
        }
    }

    // ─── MAIN TUNING LOOP ───────────────────────────────────────────
    bool done = false;
    bool exited = false;
    bool accepted = false;  // LOOKS GOOD ended the session
    
    // NOW open the log file with the user's chosen values
    openLogFile();
    
    // Diagnostic: Log the values right before tuning starts
    {
        char diagnosticDetail[160];
        snprintf(diagnosticDetail, sizeof(diagnosticDetail),
                 "STARTUP: workingKP=%.2f workingKD=%.2f (initial from angular_controller)",
                 workingKP, workingKD);
        logEvent("DIAGNOSTIC", 0, workingKP, workingKD, 0, 0, 0, 0, diagnosticDetail);
    }
    
    for (int round = 1; round <= MAX_ROUNDS && !done; round++) {
        applyPID();

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5,
            "Round %d/%d   kP=%.2f  kD=%.2f", round, MAX_ROUNDS, workingKP, workingKD);
        pros::screen::print(TEXT_SMALL, 5, 30,
            "Running all 7 turn tests (45/135/90/270/180/330/0)...");
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 48,
            "IMU will auto-detect: overshoot/undershoot/oscillation");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 63,
            "Hands OFF! Auto-classifies after all 7 turns.");
        controller.print(0, 0, "R%d kP%.1f kD%.1f", round, workingKP, workingKD);
        controller.print(1, 0, "7 turns auto...");

        double roundAvgErr = 0, roundMaxErr = 0;
        roundPeakOvershoot = 0;
        roundOvershootTurns = 0;
        roundOscillatingTurns = 0;  // NEW: Reset oscillating turn counter
        roundTotalOvershoots = 0;   // NEW: Reset total overshoot severity counter
        roundTimeoutCount = 0;
        runTurnRound(round, roundAvgErr, roundMaxErr);

        avgErrHistory[round - 1] = roundAvgErr;
        maxErrHistory[round - 1] = roundMaxErr;
        kpHistory[round - 1] = workingKP;
        kdHistory[round - 1] = workingKD;

        // Track best round found so far (TIER 3 enhancement)
        if (roundAvgErr < bestErrorFound) {
            bestErrorFound = roundAvgErr;
            bestRoundFound = round;
            bestKPFound = workingKP;
            bestKDFound = workingKD;
        }

        // Show round summary
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5,
            "Round %d COMPLETE   kP=%.2f  kD=%.2f", round, workingKP, workingKD);
        pros::screen::print(TEXT_SMALL, 5, 30,
            "All 7 turns done. Avg err: %.1f deg  Max err: %.1f deg",
            roundAvgErr, roundMaxErr);
        pros::screen::set_pen(roundMaxErr < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, 48,
            "Overall: %s", roundMaxErr < 2.0 ? "PASS — turning well" : "NEEDS TUNING");

        if (round >= 2) {
            double prevAvg = avgErrHistory[round - 2];
            bool better = roundAvgErr < prevAvg;
            pros::screen::set_pen(better ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 66,
                "Trend: %.1f -> %.1f deg  %s", prevAvg, roundAvgErr,
                better ? "IMPROVING" : "WORSENING");
        }

        pros::screen::set_pen(0xFFFF00);

        // AUTO-CLASSIFICATION: WEIGHTED VOTING from 7 turns (IMPROVED)
        // Weight scheme prioritizes cardinal angles (90°, 180°, 270°) which are most critical
        // Cardinal (90, 180, 270): 2.0x weight
        // Diagonal (45, 135, 330): 1.0x weight
        // Reference (0): 0.5x weight
        float turnWeights[7] = {1.0f, 1.0f, 2.0f, 2.0f, 2.0f, 1.0f, 0.5f};  // 45°, 135°, 90°, 270°, 180°, 330°, 0°
        
        // Calculate weighted vote counts for each classification
        double weightedVoteCounts[6] = {0, 0, 0, 0, 0, 0};
        for (int i = 0; i < 7; i++) {
            weightedVoteCounts[turnVotes[i]] += turnWeights[i];
        }
        
        // Count raw votes for summary display
        int voteCounts[6] = {};
        for (int i = 0; i < 7; i++) voteCounts[turnVotes[i]]++;
        
        // IMPROVED: Stricter validation with consistency checks
        int autoChoice = 5;  // default
        double maxWeightedVotes = 0;
        
        // Check for oscillation/overshoot contamination
        bool hasOscillation = (voteCounts[2] > 0);   // Any OSCILLATES votes
        bool hasOvershoot = (voteCounts[0] > 0);     // Any OVERSHOOT votes
        bool hasUndershoot = (voteCounts[1] > 0);    // Any UNDERSHOOT votes
        bool hasAggressive = (voteCounts[4] > 0);    // Any AGGRESSIVE votes
        
        // NEW: Rule 1 - Oscillation is a deal-breaker for LOOKS_GOOD
        if (hasOscillation) {
            if (voteCounts[5] >= 6) {
                // Many GOOD votes but still has oscillation
                // Force re-tuning with BORDERLINE classification
                autoChoice = 4;  // BORDERLINE - needs more rounds
            } else {
                // Oscillation with lower GOOD count
                autoChoice = 2;  // OSCILLATES - clearly needs correction
            }
        }
        // NEW: Rule 2 - Cardinal angle consistency check (90°, 270°, 180°)
        else if (voteCounts[5] >= 6 && !hasOscillation && !hasOvershoot) {
            // Requires 6-7 GOOD with no oscillation
            // Check if cardinal angles are consistently GOOD
            int cardinalGoodCount = 0;
            if (turnVotes[2] == 5) cardinalGoodCount++;  // 90° GOOD
            if (turnVotes[3] == 5) cardinalGoodCount++;  // 270° GOOD
            if (turnVotes[4] == 5) cardinalGoodCount++;  // 180° GOOD
            
            if (cardinalGoodCount >= 3) {
                // All cardinal angles are GOOD - stable on critical angles
                autoChoice = 5;  // LOOKS_GOOD
            } else if (cardinalGoodCount == 2) {
                // 2/3 cardinal angles good - borderline
                autoChoice = 4;  // BORDERLINE
            } else {
                // Cardinal angles not consistently GOOD
                autoChoice = 1;  // UNDERSHOOT (needs more tuning)
            }
        }
        // NEW: Rule 3 - High error even with GOOD majority
        else if (roundAvgErr > 2.0 && voteCounts[5] >= 5) {
            // Error validation: even if votes say GOOD, error too high
            autoChoice = 1;  // UNDERSHOOT
        }
        // Default: Find highest weighted votes
        else {
            for (int i = 0; i < 6; i++) {
                if (weightedVoteCounts[i] > maxWeightedVotes) {
                    maxWeightedVotes = weightedVoteCounts[i];
                    autoChoice = i;
                }
            }
        }
        
        maxWeightedVotes = weightedVoteCounts[autoChoice];

        const char* autoLabel = choiceNames[autoChoice];
        char voteSummary[160];
        snprintf(voteSummary, sizeof(voteSummary),
                 "Raw O:%d U:%d Osc:%d Sl:%d Ag:%d Good:%d | Weighted: %s (%.1f pts)",
                 voteCounts[0], voteCounts[1], voteCounts[2],
                 voteCounts[3], voteCounts[4], voteCounts[5],
                 autoLabel, maxWeightedVotes);
        logEvent("AUTO_CLASSIFY", round, workingKP, workingKD, autoChoice + 1,
                 0, 0, roundAvgErr, voteSummary);

        pros::screen::print(TEXT_SMALL, 5, 84,
            "IMU analysis: %s  (%s)", autoLabel, voteSummary);
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 100,
            "Auto-applying in 15s. Tap a button to override:");
        drawButtonArray(buttons, NUM_BUTTONS);

        // Highlight auto-selected button
        pros::screen::set_pen(0xFFFF00);
        int ax0 = buttons[autoChoice].x0 - 2;
        int ay0 = buttons[autoChoice].y0 - 2;
        int ax1 = buttons[autoChoice].x1 + 2;
        int ay1 = buttons[autoChoice].y1 + 2;
        pros::screen::draw_rect(ax0, ay0, ax1, ay1);
        pros::screen::draw_rect(ax0 - 1, ay0 - 1, ax1 + 1, ay1 + 1);

        controller.print(0, 0, "R%d -> %s", round, autoLabel);
        controller.print(1, 0, "Tap/Ctrl to override");

        // 15s countdown: auto-accept or user overrides by controller/touch
        // Controller: UP/DOWN/LEFT/RIGHT to navigate buttons, A to select, X to skip
        drainTouch();
        // Initialize selected button based on auto-detected result
        int selectedRow = (autoChoice < 3) ? 0 : 1;
        int selectedCol = (autoChoice < 3) ? autoChoice : (autoChoice - 3);
        uint32_t lastNavTime = 0;
        int choice = -1;
        bool screenDirty = true;  // Dirty flag to minimize redraws
        bool countdownScreenDrawn = false;  // Track if countdown screen has been initialized
        
        for (int sec = 15; sec > 0 && choice == -1; sec--) {
            controller.print(0, 0, "R%d [%d,%d] %s", round, selectedRow, selectedCol, autoLabel);
            controller.print(1, 0, "A=Select X=Auto B=Skip");
            
            for (int tick = 0; tick < 20 && choice == -1; tick++) {
                // ─── SCREEN REDRAW (only once at start of countdown loop) ───
                // NOTE: Do NOT erase screen here - it would clear the header text (y=5,30,48,66)
                // The header text was already drawn before the countdown loop started
                if (!countdownScreenDrawn) {
                    pros::screen::set_pen(0xFFFFFF);
                    pros::screen::print(TEXT_SMALL, 5, 84,
                        "IMU analysis: %s  (%s)", autoLabel, voteSummary);
                    pros::screen::set_pen(0xAAAAAA);
                    pros::screen::print(TEXT_SMALL, 5, 100,
                        "Auto-applying in 15s. Tap a button to override:");
                    drawButtonArray(buttons, NUM_BUTTONS);
                    countdownScreenDrawn = true;
                }
                
                // Update only the countdown text every second (tick == 0)
                if (tick == 0 || screenDirty) {
                    pros::screen::set_pen(0xFFFFFF);
                    pros::screen::print(TEXT_SMALL, 5, 115,
                        "Applying: %s in %2d s...    ", autoLabel, sec);
                    
                    // Redraw selected button highlight only when changed
                    if (screenDirty) {
                        drawButtonArray(buttons, NUM_BUTTONS);
                        int btnIdx = (selectedRow == 0) ? selectedCol : (3 + selectedCol);
                        if (btnIdx < NUM_BUTTONS) {
                            UIButton& sel = buttons[btnIdx];
                            pros::screen::set_pen(0xFFFFFF);
                            for (int i = 0; i < 5; i++) {
                                pros::screen::draw_rect(sel.x0 - 5 + i, sel.y0 - 5 + i, 
                                                       sel.x1 + 5 - i, sel.y1 + 5 - i);
                            }
                        }
                        screenDirty = false;
                    }
                }
                
                // Controller navigation
                uint32_t now = pros::millis();
                if (now - lastNavTime > 120) {  // 120ms debounce
                    if (controller.get_digital(DIGITAL_UP)) {
                        selectedRow = 0;
                        screenDirty = true;
                        lastNavTime = now;
                    } else if (controller.get_digital(DIGITAL_DOWN)) {
                        selectedRow = 1;
                        screenDirty = true;
                        lastNavTime = now;
                    } else if (controller.get_digital(DIGITAL_LEFT)) {
                        selectedCol = (selectedCol > 0) ? selectedCol - 1 : (selectedRow == 0 ? 2 : 3);
                        screenDirty = true;
                        lastNavTime = now;
                    } else if (controller.get_digital(DIGITAL_RIGHT)) {
                        int maxCol = (selectedRow == 0) ? 2 : 3;
                        selectedCol = (selectedCol < maxCol) ? selectedCol + 1 : 0;
                        screenDirty = true;
                        lastNavTime = now;
                    }
                }
                
                // A button = select highlighted button
                if (controller.get_digital_new_press(DIGITAL_A)) {
                    choice = (selectedRow == 0) ? selectedCol : (3 + selectedCol);
                    if (choice >= NUM_BUTTONS) choice = -1;
                }
                
                // X button = accept auto classification
                if (controller.get_digital_new_press(DIGITAL_X)) {
                    choice = -2;  // Special marker for auto acceptance
                }
                
                // B button = skip to next round (treat as EXIT)
                if (controller.get_digital_new_press(DIGITAL_B)) {
                    choice = 6;  // EXIT button index
                }
                
                // Handle touchscreen
                int touchChoice = detectButtonPress(buttons, NUM_BUTTONS);
                if (touchChoice != -1) {
                    choice = touchChoice;
                }
                
                pros::delay(50);
            }
        }
        bool userChose = (choice >= 0);  // a person picked this, not the auto-classifier
        if (choice == -1 || choice == -2) {
            // choice == -1: timeout (15s passed with no input)
            // choice == -2: X button pressed (explicit accept auto)
            choice = autoChoice;
            logEvent("AUTO_ACCEPTED", round, workingKP, workingKD, choice + 1,
                     0, 0, roundAvgErr, "Auto-classification accepted (no override)");
        } else {
            char overrideDetail[80];
            snprintf(overrideDetail, sizeof(overrideDetail),
                     "User overrode auto=%s with %s", autoLabel, choiceNames[choice]);
            logEvent("USER_OVERRIDE", round, workingKP, workingKD, choice + 1,
                     0, 0, roundAvgErr, overrideDetail);
        }
        pros::delay(300);

        choiceHistory[round - 1] = choice;
        choiceCounts[choice]++;
        totalRounds = round;

        double prevKP = workingKP;
        double prevKD = workingKD;
        char choiceDetail[80];
        snprintf(choiceDetail, sizeof(choiceDetail),
                 "Operator selected: %s (button %d)", choiceNames[choice], choice + 1);
        logEvent("OPERATOR_CHOICE", round, workingKP, workingKD, choice + 1,
                 0, 0, roundAvgErr, choiceDetail);

        // Process the choice
        int consecSame = 1;
        for (int r = round - 2; r >= 0; r--) {
            if (choiceHistory[r] == choice) consecSame++;
            else break;
        }
        bool escalated = (consecSame >= 3);

        double kpAdj = angKpStep(roundAvgErr);
        double kdAdj = angKdStep(roundAvgErr);
        
        // ─── MOTOR SATURATION CHECK ───
        bool motorSaturated = (roundPeakOvershoot == 0 && roundTimeoutCount > 5);  // No overshoots, many timeouts
        double avgPeakVel = 0;
        for (int i = 0; i < 7; i++) {
            // Note: peak velocity not stored per-turn in current logs, using approximation
        }

        char actionBuf[96];
        const char* actionMsg = actionBuf;
        // NEW: Session-level convergence validation (Tier 3)
        // This ensures LOOKS_GOOD is only accepted when convergence is proven
        
        // TIER 3 ENHANCEMENT: Check if error is degrading from best round (NEW)
        double errorDegradationFromBest = roundAvgErr - bestErrorFound;
        bool errorWorseThanBest = errorDegradationFromBest > 0.3;  // >0.3° worse than best
        
        if (choice == 5) {  // LOOKS_GOOD selected
            if (userChose) {
                done = true;  // the operator's decision is final
            } else if (round == 1) {
                // Auto-detected good on round 1: repeat with the SAME gains to confirm
                char insightMsg[160];
                snprintf(insightMsg, sizeof(insightMsg),
                         "Round 1 looks good (err=%.2f°) - repeating with the same gains to confirm",
                         roundAvgErr);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0, insightMsg);
            } else if (round >= 2) {
                // TIER 3 ENHANCEMENT: Check if error degraded from best round (NEW)
                if (errorWorseThanBest) {
                    char insightMsg[160];
                    snprintf(insightMsg, sizeof(insightMsg),
                             "ERROR DEGRADED: Current %.2f° is %.2f° worse than best (R%d: %.2f°)",
                             roundAvgErr, errorDegradationFromBest, bestRoundFound, bestErrorFound);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 
                             bestErrorFound, roundAvgErr, 0, insightMsg);
                    done = false;
                    choice = 1;  // Force re-tuning
                } else {
                    // Multi-round convergence validation (round 2+)
                    double prevRoundError = avgErrHistory[round - 2];
                    double currRoundError = roundAvgErr;
                    double errorChange = prevRoundError - currRoundError;
                    
                    if (errorChange < -0.5) {
                        // Error got WORSE - not converged
                        char insightMsg[160];
                        snprintf(insightMsg, sizeof(insightMsg),
                                 "Error degraded: R%d=%.2f° vs R%d=%.2f° - needs adjustment",
                                 round - 1, prevRoundError, round, currRoundError);
                        logEvent("INSIGHT", round, workingKP, workingKD, 0, 
                                 prevRoundError, currRoundError, 0, insightMsg);
                        done = false;
                        choice = 1;  // Force re-tuning
                    } else {
                        // Error stable or improving - convergence acceptable
                        char insightMsg[160];
                        snprintf(insightMsg, sizeof(insightMsg),
                                 "Convergence validated: R%d=%.2f° -> R%d=%.2f° (change=%.2f°)",
                                 round - 1, prevRoundError, round, currRoundError, errorChange);
                        logEvent("INSIGHT", round, workingKP, workingKD, 0, 
                                 prevRoundError, currRoundError, 0, insightMsg);
                        done = true;  // Accept LOOKS_GOOD
                    }
                }
            }
        }

        switch (choice) {
            case 0: {
                workingKD += kdAdj;
                if (escalated) {
                    double kpRed = kpAdj * 0.5;
                    workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                    snprintf(actionBuf, sizeof(actionBuf),
                             "ESCALATED: kP -%.2f, kD +%.2f (err=%.1f deg, 3x over)",
                             kpRed, kdAdj, roundAvgErr);
                } else {
                    snprintf(actionBuf, sizeof(actionBuf),
                             "kD +%.2f (err=%.1f deg, dampen overshoot)",
                             kdAdj, roundAvgErr);
                }
                break;
            }
            case 1: {
                // UNDERSHOOT: Smarter escalation based on motor status
                if (escalated) {
                    if (motorSaturated || workingKD <= 17.0) {
                        // Motor is likely hitting speed limit - don't reduce kD further
                        workingKP += kpAdj * 1.2;  // Increase kP MORE aggressively
                        // Keep kD steady or reduce minimally
                        double kdRed = kdAdj * 0.2;  // Only 20% reduction instead of 50%
                        if (workingKD > kdRed) workingKD -= kdRed;
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "ESCALATED (motor-aware): kP +%.2f, kD -%.2f (err=%.1f deg, motor limit detected)",
                                 kpAdj * 1.2, kdRed, roundAvgErr);
                    } else {
                        // Normal escalation - motor has room to accelerate
                        workingKP += kpAdj;
                        double kdRed = kdAdj * 0.5;
                        if (workingKD > kdRed) workingKD -= kdRed;
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "ESCALATED: kP +%.2f, kD -%.2f (err=%.1f deg, 3x under)",
                                 kpAdj, kdRed, roundAvgErr);
                    }
                } else {
                    workingKP += kpAdj;
                    snprintf(actionBuf, sizeof(actionBuf),
                             "kP +%.2f (err=%.1f deg, reach target)",
                             kpAdj, roundAvgErr);
                }
                break;
            }
            case 2: {
                // ADAPTIVE OSCILLATION ADJUSTMENT: Scale based on SEVERITY (total overshoots)
                // Higher total overshoot counts mean heading crossed target more times = worse oscillation
                // Strategy: Aggressive scaling when severity is high (many heading crossings)
                double kpScale = 1.0;
                double kdScale = 1.0;
                
                // Scale based on total overshoot severity (sum of heading crossings across all turns)
                // Example: 7 turns × 2 overshoots each = severity 14 (very bad)
                //          3 turns × 2 overshoots each = severity 6 (mild)
                if (roundTotalOvershoots >= 13) {
                    // CRITICAL: Heavy oscillation, many heading crossings
                    // Example: 7 turns with ~2 overshoots = 14 total (worst case)
                    kpScale = 4.0;  // kP -0.60 (4x base adjustment)
                    kdScale = 4.0;  // kD +4.50 (aggressive damping jump)
                } else if (roundTotalOvershoots >= 11) {
                    // Very severe: Many heading crossings
                    // Example: 6 turns with 2 overshoots = 12 total
                    kpScale = 3.5;  // kP -0.525
                    kdScale = 3.5;  // kD +3.9375
                } else if (roundTotalOvershoots >= 9) {
                    // Severe: Significant heading crossing pattern
                    // Example: 5 turns with 2 overshoots = 10 total
                    kpScale = 3.0;  // kP -0.45
                    kdScale = 3.0;  // kD +3.375
                } else if (roundTotalOvershoots >= 7) {
                    // Moderate-severe: Noticeable heading crossings
                    // Example: 4 turns with 2 overshoots = 8 total
                    kpScale = 2.5;  // kP -0.375
                    kdScale = 2.5;  // kD +2.8125
                } else if (roundTotalOvershoots >= 5) {
                    // Moderate: Some oscillation pattern
                    // Example: 3 turns with 2 overshoots = 6 total
                    kpScale = 2.0;  // kP -0.30
                    kdScale = 2.0;  // kD +2.25
                } else if (roundTotalOvershoots >= 3) {
                    // Mild: Few heading crossings
                    // Example: 2 turns with 1-2 overshoots = 3 total
                    kpScale = 1.5;  // kP -0.225
                    kdScale = 1.5;  // kD +1.6875
                }
                // 1-2 total overshoots use base scale (1.0)
                
                // EDGE CASE: Error degradation detection
                // If current round error is worse than previous round AND severity is similar,
                // reduce scaling to be more conservative (avoid making things worse)
                if (totalRounds > 0) {
                    double previousRoundError = avgErrHistory[totalRounds - 1];
                    double errorDegradation = roundAvgErr - previousRoundError;
                    
                    // If error worsened by >0.1° and severity count is within 2 of previous
                    int previousSeverity = (totalRounds > 0 && totalRounds <= MAX_ROUNDS) ? 
                                          (int)(roundTotalOvershoots) : 0;
                    
                    if (errorDegradation > 0.1) {
                        // Error is degrading - apply conservative scaling
                        // Reduce scale factor to avoid overcorrection
                        double scalingReduction = 0.65;  // Keep 65% of calculated scale
                        kpScale *= scalingReduction;
                        kdScale *= scalingReduction;
                        
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "kP -%.2f, kD +%.2f (CONSERVATIVE: err degraded +%.2f deg)",
                                 kpAdj * kpScale, kdAdj * 1.5 * kdScale, errorDegradation);
                    } else {
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "kP -%.2f, kD +%.2f (err=%.1f deg, escape %d oscillations, severity %d)",
                                 kpAdj * kpScale, kdAdj * 1.5 * kdScale, roundAvgErr, roundOscillatingTurns, roundTotalOvershoots);
                    }
                } else {
                    snprintf(actionBuf, sizeof(actionBuf),
                             "kP -%.2f, kD +%.2f (err=%.1f deg, escape %d oscillations, severity %d)",
                             kpAdj * kpScale, kdAdj * 1.5 * kdScale, roundAvgErr, roundOscillatingTurns, roundTotalOvershoots);
                }
                
                double kpRed = kpAdj * kpScale;
                double kdInc = kdAdj * 1.5 * kdScale;  // Already 1.5x base, now scaled further
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                workingKD += kdInc;
                break;
            }
            case 3: {
                workingKP += kpAdj;
                double kdRed = kdAdj * 0.5;
                if (workingKD > kdRed) workingKD -= kdRed;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP +%.2f, kD -%.2f (err=%.1f deg, speed up)",
                         kpAdj, kdRed, roundAvgErr);
                break;
            }
            case 4: {
                double kpRed = kpAdj * 0.5;
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                workingKD += kdAdj * 0.5;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP -%.2f, kD +%.2f (err=%.1f deg, smoother)",
                         kpRed, kdAdj * 0.5, roundAvgErr);
                break;
            }
            case 5:
                accepted = done;
                actionMsg = done ? "TUNING COMPLETE - values accepted"
                                 : "LOOKS GOOD - repeating with the same gains to confirm";
                break;
            case 6:
                done = true;
                exited = true;
                workingKP = startKP;
                workingKD = startKD;
                actionMsg = "EXIT - original values restored";
                break;
        }

        // ─── ENFORCE HARDWARE LIMITS ───
        // Don't tune damping below 15, or below the session's first kD if that was lower.
        // EXIT restores the original gains, so the floor must not touch them.
        const double MIN_KD = std::min(15.0, kdHistory[0]);
        if (workingKP < 0.5) workingKP = 0.5;
        if (workingKP > 20.0) workingKP = 20.0;
        if (!exited && workingKD < MIN_KD) {
            workingKD = MIN_KD;  // Enforce minimum damping
            char kdFloorMsg[80];
            snprintf(kdFloorMsg, sizeof(kdFloorMsg), 
                     "kD hit minimum (%.1f) - further reduction not recommended", MIN_KD);
            logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0, kdFloorMsg);
        }
        if (workingKD > 80.0) workingKD = 80.0;

        char actionDetail[128];
        snprintf(actionDetail, sizeof(actionDetail),
                 "%s | kP: %.2f->%.2f | kD: %.2f->%.2f | consec=%d",
                 actionMsg, prevKP, workingKP, prevKD, workingKD, consecSame);
        logEvent("ACTION_TAKEN", round, workingKP, workingKD, choice + 1,
                 prevKP, workingKP, prevKD, actionDetail);
        
        // Log adjustment applied
        {
            char msg[256];
            snprintf(msg, sizeof(msg),
                     "Adjustment: %s | kP: %.2f→%.2f, kD: %.2f→%.2f | Error: %.2f°",
                     choiceNames[choice], prevKP, workingKP, prevKD, workingKD, roundAvgErr);
            logEvent("ADJUSTMENT", round, workingKP, workingKD, choice, prevKP, workingKP, prevKD, msg);
        }

        if (escalated) {
            char escDetail[80];
            snprintf(escDetail, sizeof(escDetail),
                     "ESCALATED after %d consecutive %s - now adjusting both kP and kD",
                     consecSame, choiceNames[choice]);
            logEvent("ESCALATION", round, workingKP, workingKD, choice + 1,
                     prevKP, workingKP, 0, escDetail);
        }

        // PATTERN ANALYSIS
        if (round >= 2 && !done) {
            char insight[128] = "";
            double prevAvg = avgErrHistory[round - 2];
            double currAvg = avgErrHistory[round - 1];
            bool improving = currAvg < prevAvg;
            bool worsening = currAvg > prevAvg * 1.2;

            if (improving) {
                snprintf(insight, sizeof(insight),
                         "IMPROVING: avg err %.2f->%.2f (%.0f%% better)",
                         prevAvg, currAvg, (1.0 - currAvg / prevAvg) * 100);
            } else if (worsening) {
                snprintf(insight, sizeof(insight),
                         "WORSENING: avg err %.2f->%.2f - last adjustment may be too aggressive",
                         prevAvg, currAvg);
            }
            if (insight[0]) {
                logEvent("INSIGHT", round, workingKP, workingKD, 0, prevAvg, currAvg, 0, insight);
            }

            if (round >= 3 &&
                choiceHistory[round - 1] == choiceHistory[round - 2] &&
                choiceHistory[round - 2] == choiceHistory[round - 3]) {
                const char* stuckType = choiceNames[choiceHistory[round - 1]];
                snprintf(insight, sizeof(insight),
                         "STUCK: Same observation (%s) 3x - step sizes may be too small", stuckType);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0, insight);
            }

            if (round >= 3 &&
                choiceHistory[round - 1] != choiceHistory[round - 2] &&
                choiceHistory[round - 1] == choiceHistory[round - 3] &&
                (choiceHistory[round - 1] <= 1 && choiceHistory[round - 2] <= 1)) {
                snprintf(insight, sizeof(insight),
                         "FLIP-FLOP: Alternating %s/%s - near optimal, try smaller adjustments",
                         choiceNames[choiceHistory[round - 1]],
                         choiceNames[choiceHistory[round - 2]]);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0, insight);
            }

            double ratio = workingKD / workingKP;
            if (ratio > 8.0) {
                snprintf(insight, sizeof(insight),
                         "HIGH_RATIO: kD/kP=%.1f (>8.0) - over-damped, robot will be sluggish", ratio);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, ratio, 0, 0, insight);
            } else if (ratio < 1.5) {
                snprintf(insight, sizeof(insight),
                         "LOW_RATIO: kD/kP=%.1f (<1.5) - under-damped, expect oscillation", ratio);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, ratio, 0, 0, insight);
            }

            if (workingKP <= 0.5 || workingKP >= 20.0 || workingKD >= 80.0) {
                snprintf(insight, sizeof(insight),
                         "CLAMP_HIT: kP=%.2f kD=%.2f reached limit", workingKP, workingKD);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0, insight);
            }

            if (round >= 2 && choiceHistory[round-1] == choiceHistory[round-2]) {
                double pctChange = (prevAvg > 0.01)
                    ? std::fabs(currAvg - prevAvg) / prevAvg * 100.0 : 0;
                if (pctChange < 15.0) {
                    snprintf(insight, sizeof(insight),
                             "PLATEAU: Error stable (%.1f%% change) with same choice (%s)",
                             pctChange, choiceNames[choiceHistory[round-1]]);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, pctChange, 0, 0, insight);
                }
            }

            if (round >= 3 && improving) {
                double prevImprovement = avgErrHistory[round-3] - avgErrHistory[round-2];
                double currImprovement = prevAvg - currAvg;
                if (prevImprovement > 0 && currImprovement > 0 &&
                    currImprovement < prevImprovement * 0.5) {
                    snprintf(insight, sizeof(insight),
                             "DIMINISHING_RETURNS: Improvement shrinking (%.2f->%.2f)",
                             prevImprovement, currImprovement);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0,
                             prevImprovement, currImprovement, 0, insight);
                }
            }
            
            // ─── NEW: CONVERGENCE DETECTION ───
            if (round >= 4) {
                double lastThree[3] = {avgErrHistory[round-3], avgErrHistory[round-2], avgErrHistory[round-1]};
                double meanErr = (lastThree[0] + lastThree[1] + lastThree[2]) / 3.0;
                double spreadErr = std::max({lastThree[0], lastThree[1], lastThree[2]}) - 
                                   std::min({lastThree[0], lastThree[1], lastThree[2]});
                
                if (spreadErr < 0.4 && choiceHistory[round-1] == 1) {  // UNDERSHOOT persistent
                    snprintf(insight, sizeof(insight),
                             "CONVERGENCE_DETECTED: Error stable at %.2f±%.2f deg over 3 rounds. "
                             "Likely hardware-limited. Consider ending tuning.",
                             meanErr, spreadErr);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, meanErr, spreadErr, 0, insight);
                    
                    // Suggest exit after round 6
                    if (round >= 6) {
                        snprintf(insight, sizeof(insight),
                                 "RECOMMENDATION: After %d rounds with minimal improvement, "
                                 "error is hardware-limited. Accept current kP=%.2f kD=%.2f and test in auton.",
                                 round, workingKP, workingKD);
                        logEvent("RECOMMENDATION", round, workingKP, workingKD, 0, 0, 0, 0, insight);
                    }
                }
            }
            
            // ─── NEW: PERSISTENT UNDERSHOOT DIAGNOSIS ───
            if (round >= 5) {
                int underCount = 0;
                for (int r = round - 5; r < round; r++) {
                    if (r >= 0 && choiceHistory[r] == 1) underCount++;
                }
                if (underCount >= 5) {  // 5+ consecutive UNDERSHOOTs
                    snprintf(insight, sizeof(insight),
                             "PERSISTENT_UNDERSHOOT: %d rounds unchanged. "
                             "Check: (1) Motor acceleration asymmetry (270° vs 90°), "
                             "(2) Wheel diameter imbalance, (3) Encoder/IMU calibration.",
                             underCount);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, underCount, 0, insight);
                }
            }

            if (round >= 4) {
                bool allImproving = true, allWorsening = true;
                for (int r = 1; r < round; r++) {
                    if (avgErrHistory[r] >= avgErrHistory[r-1]) allImproving = false;
                    if (avgErrHistory[r] <= avgErrHistory[r-1]) allWorsening = false;
                }
                if (allImproving) {
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0,
                             "MONOTONIC_IMPROVE: Error decreased every round");
                } else if (allWorsening) {
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0,
                             "MONOTONIC_WORSEN: Error increased every round");
                }
            }
        }

        if (!done) {
            pros::screen::erase();
            pros::screen::set_pen(0x44CC44);
            pros::screen::print(TEXT_MEDIUM, 5, 3, "=== PICK UP ROBOT & RESET ===");
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 24, "You chose: %s%s",
                                choiceNames[choice], escalated ? " (ESCALATED)" : "");
            pros::screen::print(TEXT_SMALL, 5, 39, "Adjustment: %s", actionMsg);
            pros::screen::print(TEXT_SMALL, 5, 54, "New values: kP=%.2f  kD=%.2f",
                                workingKP, workingKD);
            pros::screen::set_pen(0xAAAAAA);
            {
                char histLine[80] = "History: ";
                for (int r = 0; r < round && r < 8; r++) {
                    char token[12];
                    snprintf(token, sizeof(token), "%s%s ",
                             r == round - 1 ? ">" : "",
                             choiceNames[choiceHistory[r]]);
                    strncat(histLine, token, sizeof(histLine) - strlen(histLine) - 1);
                }
                pros::screen::print(TEXT_SMALL, 5, 70, "%s", histLine);
            }

            if (round >= 2) {
                double prevAvg = avgErrHistory[round - 2];
                double currAvg = avgErrHistory[round - 1];
                bool better = currAvg < prevAvg;
                pros::screen::set_pen(better ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
                pros::screen::print(TEXT_SMALL, 5, 85,
                    "  Error trend: %.1f -> %.1f  %s",
                    prevAvg, currAvg, better ? "IMPROVING" : "WORSENING");
            }

            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 90, ">>> BEFORE NEXT ROUND (7 turns with kP=%.2f kD=%.2f):",
                                workingKP, workingKD);
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 105, "  1. PICK UP the robot");
            pros::screen::print(TEXT_SMALL, 5, 118, "  2. Place it back on your TAPE MARK");
            pros::screen::print(TEXT_SMALL, 5, 131, "  3. Point it the SAME direction as before");
            pros::screen::print(TEXT_SMALL, 5, 144, "  4. Set it down gently, HANDS OFF");
            controller.print(0, 0, "kP%.2f kD%.2f", workingKP, workingKD);

            waitForReady(165, "Next round");
        }
    }

    // Ran out of rounds without accepting: the last adjustment was never tested,
    // so finish on the best gains that were.
    bool usedBestRound = false;
    if (!exited && !accepted && bestRoundFound > 0) {
        workingKP = bestKPFound;
        workingKD = bestKDFound;
        usedBestRound = true;
        logEvent("USED_BEST_ROUND", bestRoundFound, workingKP, workingKD, 0, 0, 0, bestErrorFound,
                 "No round was accepted - finishing on the best tested gains");
    }

    applyPID();

    // SESSION SUMMARY LOG
    {
        int endBatt = pros::battery::get_voltage();
        int endPct = pros::battery::get_capacity();
        double endMaxMotorTemp = std::max({L1.get_temperature(), L2.get_temperature(), L3.get_temperature(),
                                           R1.get_temperature(), R2.get_temperature(), R3.get_temperature()});
        char sessionSummary[200];
        snprintf(sessionSummary, sizeof(sessionSummary),
                 "Rounds=%d | Start kP=%.2f kD=%.2f | Final kP=%.2f kD=%.2f | Batt=%dmV %d%% | MotorTemp=%.1f°C | %s",
                 totalRounds, startKP, startKD, workingKP, workingKD,
                 endBatt, endPct, endMaxMotorTemp,
                 exited ? "EXITED" : "COMPLETED");
        logEvent("SESSION_END", totalRounds, workingKP, workingKD, 0, startKP, startKD, 0,
                 sessionSummary);
    }

    char distrib[128];
    snprintf(distrib, sizeof(distrib),
             "Over=%d Under=%d Osc=%d Slow=%d Aggro=%d Good=%d Exit=%d",
             choiceCounts[0], choiceCounts[1], choiceCounts[2],
             choiceCounts[3], choiceCounts[4], choiceCounts[5], choiceCounts[6]);
    logEvent("CHOICE_DISTRIBUTION", totalRounds, workingKP, workingKD, 0, 0, 0, 0, distrib);

    for (int i = 0; i < totalRounds; i++) {
        char errHist[80];
        snprintf(errHist, sizeof(errHist),
                 "kP=%.2f kD=%.2f avg_err=%.2f max_err=%.2f choice=%s",
                 kpHistory[i], kdHistory[i], avgErrHistory[i], maxErrHistory[i],
                 choiceNames[choiceHistory[i]]);
        logEvent("HISTORY", i + 1, kpHistory[i], kdHistory[i], choiceHistory[i],
                 0, 0, avgErrHistory[i], errHist);
    }

    if (totalRounds >= 2) {
        double firstErr = avgErrHistory[0];
        double lastErr = avgErrHistory[totalRounds - 1];
        bool improved = lastErr < firstErr;
        char finalInsight[128];
        snprintf(finalInsight, sizeof(finalInsight),
                 "Overall: avg err %.2f->%.2f (%s %.0f%%) in %d rounds | kD/kP ratio=%.1f",
                 firstErr, lastErr,
                 improved ? "improved" : "worsened",
                 std::fabs(1.0 - lastErr / firstErr) * 100,
                 totalRounds, workingKD / workingKP);
        logEvent("FINAL_INSIGHT", totalRounds, workingKP, workingKD, 0,
                 firstErr, lastErr, 0, finalInsight);

        if (choiceCounts[0] > choiceCounts[1] && choiceCounts[0] > choiceCounts[2]) {
            logEvent("RECOMMENDATION", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                     "Dominant: OVERSHOOT. Consider further increasing kD or reducing kP.");
        } else if (choiceCounts[1] > choiceCounts[0] && choiceCounts[1] > choiceCounts[2]) {
            logEvent("RECOMMENDATION", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                     "Dominant: UNDERSHOOT. Consider further increasing kP.");
        } else if (choiceCounts[2] >= 2) {
            logEvent("RECOMMENDATION", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                     "Multiple OSCILLATION reports. Consider slew rate or reducing kP further.");
        }
        if (choiceCounts[3] >= 2) {
            logEvent("RECOMMENDATION", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                     "Multiple TOO_SLOW reports. kD/kP ratio may be too high.");
        }
        if (choiceCounts[4] >= 2) {
            logEvent("RECOMMENDATION", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                     "Multiple TOO_AGGRESSIVE reports. Consider lowering kP or adding slew rate.");
        }
    }

    // ADVANCED SESSION ANALYSIS
    if (totalRounds >= 1) {
        int bestRound = 0;
        double bestErr = avgErrHistory[0];
        for (int i = 1; i < totalRounds; i++) {
            if (avgErrHistory[i] < bestErr) { bestErr = avgErrHistory[i]; bestRound = i; }
        }
        char bestDetail[128];
        snprintf(bestDetail, sizeof(bestDetail),
                 "Round %d had lowest avg error %.2f deg with kP=%.2f kD=%.2f",
                 bestRound + 1, bestErr, kpHistory[bestRound], kdHistory[bestRound]);
        logEvent("BEST_ROUND", bestRound + 1, kpHistory[bestRound], kdHistory[bestRound],
                 0, 0, 0, bestErr, bestDetail);
    }

    if (totalRounds >= 3) {
        double e1 = avgErrHistory[totalRounds - 1];
        double e2 = avgErrHistory[totalRounds - 2];
        double e3 = avgErrHistory[totalRounds - 3];
        double avgLast3 = (e1 + e2 + e3) / 3.0;
        double d1 = std::fabs(e1 - avgLast3);
        double d2 = std::fabs(e2 - avgLast3);
        double d3 = std::fabs(e3 - avgLast3);
        double maxDev = d1 > d2 ? (d1 > d3 ? d1 : d3) : (d2 > d3 ? d2 : d3);
        bool converged = avgLast3 > 0.01 && maxDev < avgLast3 * 0.2;
        char convDetail[128];
        snprintf(convDetail, sizeof(convDetail),
                 "Last 3 rounds: %.2f, %.2f, %.2f (spread=%.1f%%) %s",
                 e3, e2, e1, avgLast3 > 0.01 ? maxDev / avgLast3 * 100 : 0,
                 converged ? "CONVERGED" : "NOT_CONVERGED");
        logEvent("CONVERGENCE", totalRounds, workingKP, workingKD, 0,
                 avgLast3, maxDev, 0, convDetail);

        double sum = 0, sumSq = 0;
        for (int i = 0; i < totalRounds; i++) {
            sum += avgErrHistory[i];
            sumSq += avgErrHistory[i] * avgErrHistory[i];
        }
        double mean = sum / totalRounds;
        double variance = sumSq / totalRounds - mean * mean;
        double stddev = std::sqrt(variance > 0 ? variance : 0);
        char volDetail[80];
        snprintf(volDetail, sizeof(volDetail), "mean=%.2f stddev=%.2f %s",
                 mean, stddev, stddev > mean * 0.5 ? "HIGH_VOLATILITY" : "STABLE");
        logEvent("VOLATILITY", totalRounds, workingKP, workingKD, 0, mean, stddev, 0, volDetail);
    }

    if (totalRounds >= MAX_ROUNDS && !exited && choiceCounts[5] == 0) {
        logEvent("WARNING", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                 "EXHAUSTED: Hit max rounds without LOOKS_GOOD.");
    }

    {
        int usedTypes = 0;
        for (int i = 0; i < NUM_BUTTONS - 1; i++) {
            if (choiceCounts[i] > 0) usedTypes++;
        }
        if (usedTypes >= 4 && totalRounds >= 4) {
            char warnDetail[80];
            snprintf(warnDetail, sizeof(warnDetail),
                     "%d different observations across %d rounds", usedTypes, totalRounds);
            logEvent("OPERATOR_WARNING", totalRounds, workingKP, workingKD, 0,
                     (double)usedTypes, 0, 0, warnDetail);
        }
    }

    {
        double kpDelta = workingKP - startKP;
        double kdDelta = workingKD - startKD;
        const char* direction =
            (kpDelta > 0.01 && kdDelta > 0.01)  ? "more_aggressive_and_damped" :
            (kpDelta > 0.01 && kdDelta <= 0.01)  ? "more_aggressive" :
            (kpDelta <= -0.01 && kdDelta > 0.01) ? "more_damped" :
            (kpDelta < -0.01 && kdDelta < -0.01) ? "less_aggressive_and_damped" : "minimal_change";
        char trajDetail[128];
        snprintf(trajDetail, sizeof(trajDetail),
                 "kP: %.2f %+.2f = %.2f | kD: %.2f %+.2f = %.2f | Direction: %s",
                 startKP, kpDelta, workingKP, startKD, kdDelta, workingKD, direction);
        logEvent("TRAJECTORY", totalRounds, workingKP, workingKD, 0, kpDelta, kdDelta, 0, trajDetail);
    }

    // FINAL SCREEN
    pros::screen::erase();
    if (exited) {
        pros::screen::set_pen(0xFF8800);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "=== ANGULAR PID TUNING EXITED ===");
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 5, 30, "Original values RESTORED: kP=%.2f  kD=%.2f",
                            workingKP, workingKD);
    } else {
        pros::screen::set_pen(0x44CC44);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "=== ANGULAR PID TUNING COMPLETE ===");
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 30, "FINAL: kP = %.2f   kD = %.2f", workingKP, workingKD);
    }
    pros::screen::print(TEXT_SMALL, 5, 55, "Started: kP=%.2f kD=%.2f", startKP, startKD);
    pros::screen::print(TEXT_SMALL, 5, 70,
        "Rounds: %d | Over:%d Under:%d Osc:%d Slow:%d Aggro:%d",
        totalRounds, choiceCounts[0], choiceCounts[1], choiceCounts[2],
        choiceCounts[3], choiceCounts[4]);

    if (totalRounds >= 2) {
        double firstErr = avgErrHistory[0];
        double lastErr = avgErrHistory[totalRounds - 1];
        bool improved = lastErr < firstErr;
        pros::screen::set_pen(improved ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, 88,
            "Error: %.2f -> %.2f (%s %.0f%%)",
            firstErr, lastErr,
            improved ? "IMPROVED" : "WORSENED",
            std::fabs(1.0 - lastErr / firstErr) * 100);
        
        // UI FIX: Show BEST round recommendation (NEW)
        double bestToCurrent = lastErr - bestErrorFound;
        if (usedBestRound) {
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 104,
                "Not accepted: using BEST round %d (err=%.3f)",
                bestRoundFound, bestErrorFound);
        } else if (bestToCurrent > 0.1) {
            // Error degraded significantly from best round
            pros::screen::set_pen(0xFF6600);  // Orange warning
            pros::screen::print(TEXT_SMALL, 5, 104,
                "BEST: Round %d (kP=%.2f kD=%.2f err=%.3f)",
                bestRoundFound, bestKPFound, bestKDFound, bestErrorFound);
            pros::screen::print(TEXT_SMALL, 5, 118,
                "WARNING: Current %.3f° worse (+%.2f°)",
                lastErr, bestToCurrent);
        } else {
            // Performance acceptable
            pros::screen::set_pen(0x44CC44);
            pros::screen::print(TEXT_SMALL, 5, 104,
                "BEST Round %d (err=%.3f) | Current R%d (err=%.3f)",
                bestRoundFound, bestErrorFound, totalRounds, lastErr);
        }
    }

    pros::screen::set_pen(0xFFFF00);
    pros::screen::print(TEXT_SMALL, 5, 138,
        "kD/kP ratio: %.1f  %s", workingKD / workingKP,
        (workingKD / workingKP > 2.0 && workingKD / workingKP < 6.0) ? "(healthy)" : "(check log)");

    pros::screen::set_pen(0xFFFFFF);
    if (!exited) {
        pros::screen::print(TEXT_SMALL, 5, 158,
            "UPDATE drive.cpp angular_controller with these values!");
    }
    pros::screen::print(TEXT_SMALL, 5, 176, "Full log: /usd/angular_pid_tune.csv");
    pros::screen::print(TEXT_SMALL, 5, 194, "Values active in RAM until power cycle.");

    controller.print(0, 0, "%s kP%.2f kD%.2f", exited ? "EXIT" : "DONE", workingKP, workingKD);
    controller.print(1, 0, exited ? "Values restored" : "Update drive.cpp!");

    // ─── CLEANUP: Close all open files ───────────────────────────────
    // Close trajectory files
    for (int i = 0; i < NUM_TURNS; i++) {
        if (trajFiles[i]) {
            fflush(trajFiles[i]);
            fclose(trajFiles[i]);
            trajFiles[i] = nullptr;
        }
    }
    
    // Close main log file
    if (af) {
        fflush(af);
        fclose(af);
        af = nullptr;
    }
}
