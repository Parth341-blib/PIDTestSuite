#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/push_check.h"
#include <vector>

// Simple lateral PID test: drive 24" forward
inline void lateralPIDTuning() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 2000);
    pros::delay(1000);
    chassis.tank(-127,-127);
}

// Interactive guided lateral PID tuning with brain screen UI.
// Runs 8 drive tests per round, auto-classifies via trajectory sampling.
// Logs to /usd/lateral_pid_tune_kp<kP>_kd<kD>.csv and individual trajectory files with round/PID values.
inline void guidedLateralPIDTuning() {
    // Working copies of PID values (start from current settings)
    double workingKP = lateral_controller.kP;
    double workingKD = lateral_controller.kD;
    double startKP = workingKP;
    double startKD = workingKD;
    
    // --- Placeholder for main event log file (will be opened after user input with dynamic filename) ---
    FILE* lf = nullptr;
    char mainLogFilename[128] = {};
    bool logFileOpened = false;
    
    // --- Individual trajectory files (one per test) ---
    constexpr int NUM_TESTS = 8;
    FILE* trajFiles[NUM_TESTS] = {};  // One file per test
    
    auto openTrajFile = [&](int round, int testIdx, double kP, double kD) {
        char filename[96];
        snprintf(filename, sizeof(filename), "/usd/lateral_round%d_test%d_kp%.1f_kd%.1f.txt", 
                 round, testIdx + 1, kP, kD);
        trajFiles[testIdx] = fopen(filename, "w");
    };
    
    auto closeTrajFile = [&](int testIdx) {
        if (trajFiles[testIdx]) {
            fflush(trajFiles[testIdx]);
            fclose(trajFiles[testIdx]);
            trajFiles[testIdx] = nullptr;
        }
    };
    
    auto logTrajPoint = [&](int testIdx, double x, double y) {
        if (testIdx >= 0 && testIdx < NUM_TESTS && trajFiles[testIdx]) {
            fprintf(trajFiles[testIdx], "%.2f,%.2f\n", x, y);
            fflush(trajFiles[testIdx]);  // Ensure data written to storage
        }
    };
    
    auto logEvent = [&](const char* eventType, int round, double kP, double kD,
                        int step, double target, double actual, double err,
                        const char* detail) {
        if (lf) {
            fprintf(lf, "%lu,%s,%d,%.4f,%.4f,%d,%.2f,%.2f,%.4f,%s\n",
                    (unsigned long)pros::millis(), eventType, round,
                    kP, kD, step, target, actual, err, detail);
            fflush(lf);
        }
    };

    // Lambda to open log file with current working values (called after user input)
    auto openLogFile = [&]() {
        if (!logFileOpened) {
            snprintf(mainLogFilename, sizeof(mainLogFilename), "/usd/lateral_pid_tune_kp%.1f_kd%.1f.csv", workingKP, workingKD);
            lf = fopen(mainLogFilename, "w");
            if (lf) {
                fprintf(lf, "timestamp_ms,event_type,round,kP,kD,step,target_in,actual_in,error_in,detail\n");
                fflush(lf);
                logFileOpened = true;
            }
        }
    };

    // Proportional step sizing based on error magnitude
    // Lateral error is in inches. Under ~1" is good, 1-2" moderate, >2" large.
    auto latKpStep = [](double avgErr) -> double {
        // Bigger error → bigger kP step (0.15 for tiny, up to 1.0 for large)
        if (avgErr < 0.75) return 0.15;
        if (avgErr < 1.5)  return 0.25 + (avgErr - 0.75) * 0.20;  // 0.25-0.40
        if (avgErr < 3.0)  return 0.40 + (avgErr - 1.5) * 0.13;   // 0.40-0.60
        return 0.60 + std::min((avgErr - 3.0) * 0.10, 0.40);      // 0.60-1.00
    };
    auto latKdStep = [](double avgErr) -> double {
        // Bigger error → bigger kD step (0.4 for tiny, up to 3.0 for large)
        if (avgErr < 0.75) return 0.4;
        if (avgErr < 1.5)  return 0.75 + (avgErr - 0.75) * 0.33;   // 0.75-1.0
        if (avgErr < 3.0)  return 1.0 + (avgErr - 1.5) * 0.67;     // 1.0-2.0
        return 2.0 + std::min((avgErr - 3.0) * 0.25, 1.0);         // 2.0-3.0
    };
    constexpr int MAX_ROUNDS = 10;
    constexpr int NUM_BUTTONS = 7;

    // History tracking
    int choiceHistory[MAX_ROUNDS] = {};
    double avgErrHistory[MAX_ROUNDS] = {};
    double maxErrHistory[MAX_ROUNDS] = {};
    double driftHistory[MAX_ROUNDS] = {};
    double kpHistory[MAX_ROUNDS] = {};
    double kdHistory[MAX_ROUNDS] = {};
    int totalRounds = 0;
    int choiceCounts[NUM_BUTTONS] = {};
    const char* choiceNames[NUM_BUTTONS] = {
        "OVERSHOOT", "UNDERSHOOT", "OSCILLATES",
        "TOO_SLOW", "TOO_AGGRESSIVE", "LOOKS_GOOD", "EXIT"
    };
    double lastRoundDrift = 0; // set by runDriveRound, stored per round
    
    // Best round tracking (for accurate reporting of best performance)
    int bestRoundFound = 0;
    bool bestHadEnoughTests = false;
    double bestErrorFound = 999.0;
    double bestMaxErrFound = 999.0;  // Option 3: two-tier selection (avgErr primary, maxErr secondary)
    double bestKPFound = workingKP;
    double bestKDFound = workingKD;

    // 7 buttons: 3 top row + 3 bottom row + EXIT small at bottom-right
    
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
        // Update the LIVE lateral PID controller exposed by LemLib
        // Uses the setGains() method added to LemLib PID class
        // This updates the protected kP, kI, kD members at runtime
        setPIDGains(chassis.lateralPID, lateral_controller, workingKP, 0, workingKD);
        
        // Also update the original lateral_controller for reference
        lateral_controller.kP = workingKP;
        lateral_controller.kD = workingKD;
    };



    // Drive test patterns — cycle through different distances each round
    struct DriveTest {
        float distance;   // inches
        bool includeReverse;
        const char* desc;
    };
    DriveTest tests[] = {
        {24, false, "24in fwd"},
        {24, true,  "24in fwd+rev"},
        {12, false, "12in short"},
        {12, true,  "12in fwd+rev"},
        {48, false, "48in fwd"},
        {48, true,  "48in fwd+rev"},
        {72, false, "72in fwd"},
        {72, true,  "72in fwd+rev"},
    };

    // ─── HYBRID CLASSIFICATION: Error-Magnitude Weighting + Distance Stratification ───
    
    // Get distance weight multiplier (longer distances reveal instability better)
    auto getDistanceWeight = [](float targetDistance) -> float {
        if (targetDistance < 18.0) return 1.0;      // 12" = baseline
        if (targetDistance < 36.0) return 1.5;      // 24" = 1.5x weight
        if (targetDistance < 54.0) return 2.0;      // 48" = 2.0x weight
        return 3.0;                                  // 72"+ = 3.0x weight (CRITICAL!)
    };
    
    // Distance stratification validation with RELAXED thresholds in early rounds
    // Purpose: Allow initial tuning to find ballpark values, then tighten acceptance criteria
    auto getDistanceThreshold = [](int round) -> float {
        // Relax thresholds in initial rounds to find the right kP/kD ballpark
        // Then tighten to ensure final tuning is precise
        if (round <= 2) return 2.5f;      // Rounds 1-2: Very relaxed (2.5" allows broad search)
        if (round <= 4) return 2.0f;      // Rounds 3-4: Relaxed (2.0" narrows to good range)
        return 1.5f;                       // Rounds 5+: Strict (1.5" final acceptance)
    };
    
    struct DistanceBucket {
        float minDist;
        float maxDist;
        const char* name;
        float maxError;  // All buckets must pass this threshold
    };
    
    auto validateAllDistanceBuckets = [&](const std::vector<double>& testErrors, const std::vector<float>& testDistances, int round) -> bool {
        float threshold = getDistanceThreshold(round);
        std::vector<DistanceBucket> buckets = {
            {10.0, 15.0, "SHORT",  threshold},
            {20.0, 30.0, "MEDIUM", threshold},
            {40.0, 55.0, "LONG",   threshold},
            {70.0, 75.0, "XLARGE", threshold}
        };
        
        for (const auto& bucket : buckets) {
            double bucketError = 0.0;
            int bucketCount = 0;
            
            for (size_t i = 0; i < testDistances.size(); i++) {
                if (testDistances[i] >= bucket.minDist && testDistances[i] <= bucket.maxDist) {
                    bucketError += testErrors[i];
                    bucketCount++;
                }
            }
            
            if (bucketCount == 0) continue;  // Skip empty buckets
            
            double avgBucketError = bucketError / bucketCount;
            
            // Log bucket result
            char bucketMsg[80];
            snprintf(bucketMsg, sizeof(bucketMsg),
                     "DISTANCE_CHECK: %s avg=%.2f\" %s threshold=%.1f\"",
                     bucket.name, avgBucketError,
                     avgBucketError <= bucket.maxError ? "PASS" : "FAIL",
                     bucket.maxError);
            logEvent("INSIGHT", 0, workingKP, workingKD, 0,
                     (double)bucketCount, avgBucketError, 0, bucketMsg);
            
            // If ANY bucket fails, return false
            if (avgBucketError > bucket.maxError) {
                return false;
            }
        }
        
        return true;  // All buckets passed
    };
    
    // Where the moves ended this round, and how many tests oscillated.
    // Filled in by runDriveRound, read by the classifier below.
    int roundShortMoves = 0;        // moves that ended >0.5" short of the target
    int roundLongMoves = 0;         // moves that ended >0.5" past the target
    int roundOscillationTests = 0;  // how many tests showed oscillation this round

    // When the error is too high, use what the robot actually did to pick the fix.
    // Returns `fallback` when the moves show no clear direction.
    auto diagnoseHighError = [&](int fallback) -> int {
        if (roundOscillationTests > 0 &&
            roundOscillationTests >= std::max(roundShortMoves, roundLongMoves)) return 2;  // OSCILLATES
        if (roundShortMoves > roundLongMoves) return 1;  // UNDERSHOOT
        if (roundLongMoves > roundShortMoves) return 0;  // OVERSHOOT
        return fallback;
    };

    // Hybrid classification: Weighted error magnitude + distance stratification
    auto classifyRoundHybrid = [&](int round, double roundAvgErr, double roundMaxErr,
                                   const std::vector<double>& allTestErrors,
                                   const std::vector<float>& allTestDistances) -> int {
        // STEP 1: Calculate distance-weighted average error
        double totalWeight = 0.0;
        double weightedErrorSum = 0.0;
        
        for (size_t i = 0; i < allTestDistances.size(); i++) {
            float distWeight = getDistanceWeight(allTestDistances[i]);
            weightedErrorSum += (allTestErrors[i] * distWeight);
            totalWeight += distWeight;
        }
        
        double weightedAvgError = (totalWeight > 0.0) ? (weightedErrorSum / totalWeight) : 0.0;
        
        // Log weighted error
        char weightedMsg[96];
        snprintf(weightedMsg, sizeof(weightedMsg),
                 "WEIGHTED_ANALYSIS: unweighted=%.2f\" weighted=%.2f\"",
                 roundAvgErr, weightedAvgError);
        logEvent("INSIGHT", round, workingKP, workingKD, 0,
                 roundAvgErr, weightedAvgError, 0, weightedMsg);
        
        // STEP 2: Check max error veto (if ANY test peaks beyond safe threshold)
        if (roundMaxErr > 5.0) {
            char vetoMsg[80];
            snprintf(vetoMsg, sizeof(vetoMsg),
                     "MAX_ERROR_VETO: %.2f\" exceeds 5.0\" limit → %s",
                     roundMaxErr, choiceNames[diagnoseHighError(2)]);
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     0, roundMaxErr, 0, vetoMsg);
            return diagnoseHighError(2);
        }
        
        // STEP 3: Validate all distance buckets (each must avg < threshold based on round)
        bool allBucketsPass = validateAllDistanceBuckets(allTestErrors, allTestDistances, round);
        
        if (!allBucketsPass) {
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     0, 0, 0, "DISTANCE_STRATIFICATION: At least one bucket failed");
            return diagnoseHighError(2);
        }
        
        // STEP 4: Interpret weighted error
        if (weightedAvgError < 0.4) {
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     0, weightedAvgError, 0, "EXCELLENT: Weighted error < 0.4\"");
            return 5;  // LOOKS_GOOD
        } else if (weightedAvgError < 0.8) {
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     0, weightedAvgError, 0, "GOOD: Weighted error < 0.8\"");
            return 5;  // LOOKS_GOOD
        } else if (weightedAvgError < 1.2) {
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     0, weightedAvgError, 0, "MODERATE: Weighted error < 1.2\", may need undershoot fix");
            return diagnoseHighError(1);
        } else {
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     0, weightedAvgError, 0, "HIGH: Weighted error >= 1.2\" → NEEDS_TUNING");
            return diagnoseHighError(2);
        }
    };

    // Helper: run ALL 8 drive tests in one round, return avg/max error
    int testVotes[8] = {}; // per-test classification: 0=OVER 1=UNDER 2=OSCIL 3=SLOW 4=AGGRO 5=GOOD
    std::vector<double> roundTestErrors;  // Collect errors for distance stratification
    std::vector<float> roundTestDistances;  // Collect distances for weighting
    double roundPeakOvershoot = 0;  // max overshoot past target across all tests
    int roundOvershootTests = 0;    // how many tests had any overshoot
    int roundTimeoutTests = 0;      // how many tests timed out
    bool skipFirstTest = false;     // SKIP tapped on the screen between rounds

    // SKIP: leave test t unmeasured and check the odom pod by hand instead
    auto skipTest = [&](int round, int t, const char* when) {
        testVotes[t] = -1; // no vote
        logEvent("TEST_SKIPPED", round, workingKP, workingKD, t + 1,
                 tests[t].distance, 0, 0, when);
        handPushCheck();
    };

    // Between sub-tests: reposition, then READY or SKIP. Returns true for SKIP.
    // After a hand push somebody is holding the robot, so never auto-start then.
    auto promptNextTest = [&](int next, bool afterPush) -> bool {
        if (afterPush) pros::screen::erase();
        pros::screen::set_pen(0x44CC44);
        pros::screen::print(TEXT_MEDIUM, 5, 115,
            "=== PICK UP ROBOT & RESET ===");
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 5, 138,
            "1. Pick up  2. Tape mark  3. Point STRAIGHT  4. Set down");
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 155,
            "NEXT TEST: %s  (kP=%.2f kD=%.2f)",
            tests[next].desc, workingKP, workingKD);
        controller.print(0, 0, "Next: %s", tests[next].desc);
        return waitReadyOrSkip(178, "Next test", afterPush ? 0 : 30);
    };
    auto runDriveRound = [&](int round, double& outAvgErr, double& outMaxErr) {
        double totalErr = 0, maxErr = 0;
        double totalDrift = 0, maxDrift = 0;
        int errCount = 0;
        roundOscillationTests = 0;
        roundShortMoves = 0;
        roundLongMoves = 0;
        roundPeakOvershoot = 0;
        roundOvershootTests = 0;
        roundTimeoutTests = 0;
        roundTestErrors.clear();  // Reset for this round
        roundTestDistances.clear();
        for (int i = 0; i < NUM_TESTS; i++) testVotes[i] = 5; // default GOOD

        logEvent("ROUND_START", round, workingKP, workingKD, 0, 0, 0, 0,
                 "Running all 8 drive tests");

        bool skipNext = skipFirstTest;
        skipFirstTest = false;
        for (int t = 0; t < NUM_TESTS; t++) {
            DriveTest& test = tests[t];
            const bool lastTest = (t == NUM_TESTS - 1);

            if (skipNext) {
                skipTest(round, t, "skipped before the drive");
                skipNext = !lastTest && promptNextTest(t + 1, true);
                continue;
            }

            // Show which sub-test is running
            pros::screen::erase();
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 5,
                "Round %d   Test %d/%d   kP=%.2f  kD=%.2f",
                round, t + 1, NUM_TESTS, workingKP, workingKD);
            pros::screen::print(TEXT_SMALL, 5, 30,
                "Running: %s", test.desc);
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 48,
                "WATCH: Does it go TOO FAR? STOP SHORT? WOBBLE?");
            controller.print(0, 0, "R%d T%d/%d X=Skip", round, t + 1, NUM_TESTS);
            controller.print(1, 0, "%s", test.desc);

            chassis.setPose(0, 0, 0);
            pros::delay(200);

            logEvent("TEST_START", round, workingKP, workingKD, t + 1,
                     test.distance, 0, 0, test.desc);
            
            // Open trajectory file for this test (include round and PID values)
            openTrajFile(round, t, workingKP, workingKD);
            lemlib::MoveToPointParams fwdParams;
            fwdParams.forwards = true;
            fwdParams.maxSpeed = 127;

            // ─── ASYNC FORWARD MOVE WITH TRAJECTORY SAMPLING ────────
            // Sample Y position every 20ms to detect oscillation (target crossings)
            int timeout = (test.distance > 48) ? 8000 : (test.distance > 36) ? 6000 : 4000;
            constexpr int MAX_POS_SAMPLES = 500; // 20ms * 500 = 10s max
            float ySamples[MAX_POS_SAMPLES];
            int numPosSamples = 0;
            int overshootCount = 0;    // times Y crossed past target and reversed
            float peakOvershoot = 0;   // max inches past target
            bool wasOverTarget = false; // was Y beyond target in previous sample?
            float peakSpeed = 0;       // max Y velocity (in/s)

            bool skipped = false; // SKIP tapped during the forward drive
            bool pushAfter = false; // SKIP tapped during the reverse drive
            SkipWatcher skipButton;

            uint32_t tBefore = pros::millis();
            chassis.moveToPoint(0, test.distance, timeout, fwdParams, true); // async=true

            // Poll position at ~20ms intervals until motion completes or timeout+500ms
            while (pros::millis() - tBefore < (uint32_t)(timeout + 500) && numPosSamples < MAX_POS_SAMPLES) {
                if (skipButton.pressed()) {
                    skipped = true;
                    break;
                }

                lemlib::Pose sp = chassis.getPose();
                float y = sp.y;
                ySamples[numPosSamples] = y;
                
                // Log x,y trajectory point
                logTrajPoint(t, sp.x, sp.y);

                // Check if Y is past the target (overshoot)
                bool overTarget = (y > test.distance + 0.3f); // 0.3" dead band
                if (overTarget) {
                    if (!wasOverTarget) overshootCount++;
                    // Keep updating while past the target so this is the true peak
                    float mag = y - (float)test.distance;
                    if (mag > peakOvershoot) peakOvershoot = mag;
                }
                wasOverTarget = overTarget;

                // Track peak Y velocity
                if (numPosSamples > 0) {
                    float dy = y - ySamples[numPosSamples - 1];
                    float vel = std::fabs(dy) / 0.020f; // in/s
                    if (vel > peakSpeed) peakSpeed = vel;
                }

                numPosSamples++;

                // Check if motion is done (robot settled near target)
                // LemLib sets motion done internally; we detect by checking if
                // robot has been nearly still for 200ms (10 samples)
                if (numPosSamples > 15) {
                    float recentRange = 0;
                    for (int k = numPosSamples - 10; k < numPosSamples - 1; k++) {
                        float diff = std::fabs(ySamples[k + 1] - ySamples[k]);
                        if (diff > recentRange) recentRange = diff;
                    }
                    // If max movement in last 10 samples < 0.05" AND we're past 500ms
                    // the motion has settled
                    if (recentRange < 0.05f && (pros::millis() - tBefore) > 500) break;
                }

                pros::delay(20);
            }
            chassis.cancelMotion(); // ensure motion is stopped

            if (skipped) {
                closeTrajFile(t);
                skipTest(round, t, "stopped during the drive");
                skipNext = !lastTest && promptNextTest(t + 1, true);
                continue;
            }

            uint32_t tAfter = pros::millis();
            pros::delay(300); // brief settle
            lemlib::Pose p = chassis.getPose();
            double fwdErr = std::fabs(p.y - test.distance);
            double lateralDrift = std::fabs(p.x);
            if (p.y < test.distance - 0.5) roundShortMoves++;
            else if (p.y > test.distance + 0.5) roundLongMoves++;
            uint32_t fwdTime = tAfter - tBefore;
            bool fwdTimeout = fwdTime >= (uint32_t)timeout;

            // Detect direction reversals in trajectory (sign changes in dy)
            // Improved: Only count reversals with sustained velocity (>5 in/s) to exclude settling vibration
            // Increased dead band from 0.1" to 0.25" to ignore deceleration phase noise
            int directionReversals = 0;
            if (numPosSamples > 6) {
                // Smooth: compare in windows of 3 to avoid noise, with higher dead band
                int lastDir = 0; // +1=forward, -1=backward
                const float DEADBAND = 0.25f; // increased from 0.1" to filter deceleration
                const float MIN_VELOCITY = 5.0f; // in/s - minimum speed for direction change to count
                
                for (int k = 2; k < numPosSamples; k++) {
                    float dy = ySamples[k] - ySamples[k - 2];
                    float absVel = std::fabs(dy) / 0.040f; // velocity in in/s (40ms apart)
                    
                    // Only count direction changes during sustained motion (velocity > threshold)
                    if (absVel > MIN_VELOCITY) {
                        int curDir = (dy > DEADBAND) ? 1 : (dy < -DEADBAND) ? -1 : 0;
                        if (curDir != 0 && lastDir != 0 && curDir != lastDir) {
                            directionReversals++;
                        }
                        if (curDir != 0) lastDir = curDir;
                    }
                }
            }

            pros::screen::set_pen(fwdErr < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 68,
                "  Fwd %.0f\" -> (%.1f, %.1f)  err:%.1f\"  drift:%.1f\"  %lums %s",
                test.distance, p.x, p.y, fwdErr, lateralDrift,
                (unsigned long)fwdTime, fwdErr < 1.0 ? "OK" : "HIGH");

            // Show oscillation data on screen if detected (using improved thresholds)
            // Only show if there's genuine oscillation risk: multiple overshoots + peak, or very high reversals
            if ((overshootCount >= 2 && peakOvershoot > 1.5) || directionReversals >= 5) {
                pros::screen::set_pen(0xFF8800);
                pros::screen::print(TEXT_SMALL, 5, 84,
                    "  OSCILLATION: %d overshoots (peak %.1f\"), %d dir-reversals",
                    overshootCount, peakOvershoot, directionReversals);
            } else if (overshootCount >= 2 || directionReversals >= 3) {
                // Mild oscillation signals (below threshold for full OSCILLATES classification)
                pros::screen::set_pen(0xFFAA00);
                pros::screen::print(TEXT_SMALL, 5, 84,
                    "  MILD: %d overshoots (peak %.1f\"), %d reversals",
                    overshootCount, peakOvershoot, directionReversals);
            }

            char fwdDetail[128];
            snprintf(fwdDetail, sizeof(fwdDetail),
                     "%s settle=%lums drift=%.2f oscOvers=%d dirRevs=%d peakOver=%.2f spd=%.0f samples=%d",
                     fwdTimeout ? "TIMEOUT" : "SETTLED", (unsigned long)fwdTime, lateralDrift,
                     overshootCount, directionReversals, peakOvershoot, peakSpeed, numPosSamples);
            logEvent("MOVE_FWD", round, workingKP, workingKD, t + 1,
                     test.distance, p.y, fwdErr, fwdDetail);

            // Track test error and distance for hybrid classification
            roundTestErrors.push_back(fwdErr);
            roundTestDistances.push_back(test.distance);
            
            totalErr += fwdErr;
            errCount++;
            if (fwdErr > maxErr) maxErr = fwdErr;
            totalDrift += lateralDrift;
            if (lateralDrift > maxDrift) maxDrift = lateralDrift;

            if (test.includeReverse) {
                // Reverse move back to origin
                lemlib::MoveToPointParams revParams;
                revParams.forwards = false;
                revParams.maxSpeed = 80;
                int revTimeout = (test.distance > 48) ? 8000 : (test.distance > 36) ? 6000 : 4000;
                uint32_t rBefore = pros::millis();
                chassis.moveToPoint(0, 0, revTimeout, revParams, true); // async so SKIP can stop it
                while (chassis.isInMotion()) {
                    if (skipButton.pressed()) {
                        chassis.cancelMotion();
                        pushAfter = true;
                        break;
                    }
                    pros::delay(10);
                }
                uint32_t rAfter = pros::millis();
                if (!pushAfter) pros::delay(1000); // extra settle time
                lemlib::Pose p2 = chassis.getPose();
                double returnErr = std::sqrt(p2.x * p2.x + p2.y * p2.y);
                if (pushAfter) {}  // stopped by SKIP: says nothing about the gains
                else if (p2.y > 0.5) roundShortMoves++;       // reverse move: short means y > 0
                else if (p2.y < -0.5) roundLongMoves++;
                uint32_t revTime = rAfter - rBefore;
                bool revTimedOut = revTime >= (uint32_t)revTimeout;

                if (pushAfter) {
                    // The forward result still counts, the return did not happen
                    logEvent("REV_SKIPPED", round, workingKP, workingKD, t + 1,
                             0, p2.y, 0, "stopped during the return drive");
                } else {
                    pros::screen::set_pen(returnErr < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
                    pros::screen::print(TEXT_SMALL, 5, 84,
                        "  Rev -> (%.1f, %.1f)  return_err:%.1f\"  %lums",
                        p2.x, p2.y, returnErr, (unsigned long)revTime);

                    char revDetail[80];
                    snprintf(revDetail, sizeof(revDetail), "%s settle=%lums return_err=%.2f",
                             revTimedOut ? "TIMEOUT" : "SETTLED", (unsigned long)revTime, returnErr);
                    logEvent("MOVE_REV", round, workingKP, workingKD, t + 1,
                             0, p2.y, returnErr, revDetail);

                    // Track reverse error (2D return to origin) for the same distance bucket
                    // Use max of forward and reverse error to be conservative
                    double maxTestErr = std::max(fwdErr, returnErr);
                    if (roundTestErrors.size() > 0) {
                        // Replace the last entry with the combined max error
                        roundTestErrors.back() = maxTestErr;
                    }
                
                    totalErr += returnErr;
                    errCount++;
                    if (returnErr > maxErr) maxErr = returnErr;
                }
            }

            // ─── PER-TEST AUTO-CLASSIFICATION (position + trajectory data) ─────
            // Now uses trajectory sampling with improved thresholds:
            // - Increased dead band to 0.25" (filter deceleration)
            // - Velocity threshold 5 in/s (exclude settling vibration)
            // - Require peak overshoot > 1.5" for true oscillation diagnosis
            double pctErr = (test.distance > 0) ? (fwdErr / test.distance * 100.0) : 0;
            bool wentPast = (p.y > test.distance + 0.5); // final position past target >0.5"
            bool stoppedShort = (p.y < test.distance - 0.5); // final position short >0.5"

            int vote = 5; // default GOOD
            
            // IMPROVED OSCILLATION DETECTION: Multiple conditions for true oscillation
            // Requires BOTH confirmed overshoots with significant peak OR very high direction reversals
            bool hasMultipleOvershoots = (overshootCount >= 2 && peakOvershoot > 1.5);
            bool hasHighDirectionReversals = (directionReversals >= 5);  // Increased from 3→5 (excludes settling)
            bool severeOscillation = (directionReversals >= 4 && peakOvershoot > 1.0);
            
            if (hasMultipleOvershoots || hasHighDirectionReversals) {
                // OSCILLATES — confirmed by peak overshoot AND multiple crossings/reversals with velocity check
                vote = 2;
            } else if (severeOscillation) {
                // Borderline: some reversals with measurable overshoot and high error
                // Only classify as OSCILLATES if error is high; otherwise treat as OVERSHOOT
                vote = (fwdErr > 1.0) ? 2 : 0;  // OSCILLATES if error high, otherwise OVERSHOOT
            } else if (fwdErr < 1.0 && lateralDrift < 1.5 && overshootCount <= 1) {
                // Good final accuracy even with minor overshoot (transient, self-corrected)
                if (overshootCount == 1 && peakOvershoot < 2.0) {
                    vote = 5; // GOOD — single transient peak < 2", recovered well
                } else if (overshootCount == 0) {
                    vote = 5; // GOOD — clean approach, no overshoot
                } else {
                    // Single overshoot >2" but recovered to <1" error
                    // Root cause: brief aggressive acceleration, good damping recovered it
                    vote = 0; // OVERSHOOT — large peak but self-corrected
                }
            } else if (overshootCount == 1 && (fwdErr >= 2.0 || peakOvershoot >= 3.0)) {
                // Single overshoot but persistent final error OR extreme peak
                // Root cause: kP too high OR kD insufficient to recover
                if (peakOvershoot >= 3.0 && fwdErr < 2.0) {
                    vote = 0; // OVERSHOOT — extreme peak but recovered OK (very aggressive acceleration)
                } else if (peakOvershoot < 1.5 && fwdErr >= 2.0) {
                    vote = 1; // UNDERSHOOT misclassified as overshoot-recovery (minor peak, final error high)
                } else {
                    vote = 0; // OVERSHOOT that did NOT self-correct
                }
            } else if (wentPast && fwdErr > 1.0) {
                // Final position past target with significant error
                // Distinguish: mild overshoot that didn't recover vs severe overshoot
                double pctOver = (test.distance > 0) ? (fwdErr / test.distance * 100.0) : 0;
                if (pctOver > 15.0 && peakOvershoot > 2.5) {
                    vote = 0; // OVERSHOOT — severe, final position well past
                } else if (pctOver > 5.0) {
                    vote = 0; // OVERSHOOT — moderate, needs damping
                } else {
                    // Borderline: minor overshoot that didn't fully recover
                    vote = (peakOvershoot > 3.0) ? 0 : 5; // OVERSHOOT only if peak was significant
                }
            } else if (stoppedShort && fwdErr > 3.0 && fwdTimeout) {
                // Motion timed out while far from target
                if (peakSpeed < 15.0) {
                    vote = 3; // TOO_SLOW — barely moved + timed out (needs kP or profile tuning)
                } else {
                    vote = 1; // UNDERSHOOT with timeout (reached decent speed but not far enough)
                }
            } else if (stoppedShort && fwdErr > 1.5 && !fwdTimeout) {
                // Clean undershoot: stopped short of target, adequate settling time
                // Distinguish severity based on distance
                double pctShort = (test.distance > 0) ? (fwdErr / test.distance * 100.0) : 0;
                if (pctShort > 20.0) {
                    vote = 1; // UNDERSHOOT — significant percentage short (needs more kP)
                } else if (pctShort > 10.0) {
                    vote = 1; // UNDERSHOOT — minor, but consistent
                } else {
                    vote = 5; // GOOD — within acceptable tolerance
                }
            } else if (stoppedShort && fwdErr > 1.0) {
                vote = 1; // UNDERSHOOT — final position significantly short
            } else if (lateralDrift > 2.5) {
                vote = 4; // TOO_AGGRESSIVE — high lateral drift
            } else if (peakSpeed > 80.0 && fwdErr < 1.5) {
                vote = 4; // TOO_AGGRESSIVE — very fast snap but accuracy OK
            } else if (fwdErr > 1.0 && overshootCount == 0 && !wentPast) {
                // Only generic UNDERSHOOT if error is real and not overshooting
                vote = 1; // UNDERSHOOT
            }
            testVotes[t] = vote;

            // Aggregate round-level trajectory data
            if (overshootCount > 0) {
                roundOvershootTests++;
                if (peakOvershoot > roundPeakOvershoot) roundPeakOvershoot = peakOvershoot;
            }
            // Track oscillation: requires multiple overshoots with peak OR high direction reversals (improved thresholds)
            if ((overshootCount >= 2 && peakOvershoot > 1.5) || directionReversals >= 5) roundOscillationTests++;
            if (fwdTimeout) roundTimeoutTests++;

            // Log oscillation details for this test
            if (overshootCount > 0 || directionReversals >= 2) {
                char oscDetail[128];
                snprintf(oscDetail, sizeof(oscDetail),
                         "TRAJECTORY: %d overshoots, %d dir_reversals, peak_over=%.2f\", "
                         "peak_spd=%.0f in/s, vote=%s, samples=%d",
                         overshootCount, directionReversals, peakOvershoot,
                         peakSpeed, choiceNames[vote], numPosSamples);
                logEvent("TRAJECTORY", round, workingKP, workingKD, t + 1,
                         test.distance, (double)peakOvershoot, (double)directionReversals, oscDetail);
            }

            // Log drift warning if significant
            if (lateralDrift > 1.5) {
                char driftWarn[80];
                snprintf(driftWarn, sizeof(driftWarn),
                         "DRIFT_WARNING: %.1f\" drift on %s",
                         lateralDrift, test.desc);
                logEvent("INSIGHT", round, workingKP, workingKD, t + 1,
                         lateralDrift, test.distance, 0, driftWarn);
            }

            // Show sub-test result
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 104,
                "Test %d/%d done.  err=%.1f\"  drift=%.1f\"",
                t + 1, NUM_TESTS, fwdErr, lateralDrift);
            
            // Close trajectory file for this test
            closeTrajFile(t);

            if (pushAfter) handPushCheck();
            if (!lastTest) skipNext = promptNextTest(t + 1, pushAfter);
        }

        // Aggregate results across all tests
        outAvgErr = (errCount > 0) ? totalErr / errCount : 0;
        outMaxErr = maxErr;
        const int measured = (int)roundTestErrors.size(); // skipped tests do not count
        lastRoundDrift = (measured > 0) ? totalDrift / measured : 0;

        char summary[128];
        snprintf(summary, sizeof(summary),
                 "avg=%.2f max=%.2f avgDrift=%.2f oscTests=%d overTests=%d timeouts=%d peakOver=%.1f %s (%d moves)",
                 outAvgErr, outMaxErr, lastRoundDrift,
                 roundOscillationTests, roundOvershootTests, roundTimeoutTests, roundPeakOvershoot,
                 outMaxErr < 1.0 ? "PASS" : "NEEDS_TUNING", errCount);
        logEvent("ROUND_SUMMARY", round, workingKP, workingKD, 0,
                 0, 0, outAvgErr, summary);

        // Log round-level oscillation insight if any tests oscillated
        if (roundOscillationTests > 0) {
            char oscInsight[128];
            snprintf(oscInsight, sizeof(oscInsight),
                     "OSCILLATION_ROUND: %d/%d tests oscillated, peakOvershoot=%.2f\" - "
                     "kD may be too low (kD/kP=%.1f)",
                     roundOscillationTests, NUM_TESTS, roundPeakOvershoot,
                     workingKP > 0.01 ? workingKD / workingKP : 999.0);
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     (double)roundOscillationTests, roundPeakOvershoot, 0, oscInsight);
        }

        // Log if overshoot was detected even when not classified as oscillation
        if (roundOvershootTests > 0 && roundOscillationTests == 0) {
            char overInsight[128];
            snprintf(overInsight, sizeof(overInsight),
                     "OVERSHOOT_ROUND: %d/%d tests had overshoot (peak=%.2f\") but below oscillation threshold",
                     roundOvershootTests, NUM_TESTS, roundPeakOvershoot);
            logEvent("INSIGHT", round, workingKP, workingKD, 0,
                     (double)roundOvershootTests, roundPeakOvershoot, 0, overInsight);
        }
    };

    // ─── INITIAL COUNTDOWN ──────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== LATERAL (DRIVING) PID TUNING ===");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 28, "This tool helps the robot drive straighter & stop accurately.");
    pros::screen::print(TEXT_SMALL, 5, 43, "HOW IT WORKS:");
    pros::screen::print(TEXT_SMALL, 5, 56, "  1. Place robot on FLAT ground, MARK spot with tape");
    pros::screen::print(TEXT_SMALL, 5, 69, "  2. Make sure 80+ inches of CLEAR SPACE ahead");
    pros::screen::print(TEXT_SMALL, 5, 82, "  3. Robot runs 8 different drive tests (12\"-72\")");
    pros::screen::print(TEXT_SMALL, 5, 95, "  4. WATCH each test - did it stop at the right spot?");
    pros::screen::print(TEXT_SMALL, 5, 108, "  5. After all 8 tests, tap the OVERALL best match");
    pros::screen::print(TEXT_SMALL, 5, 121, "  6. Between each test, PICK UP robot & put it back");
    pros::screen::set_pen(0xFFFF00);
    pros::screen::print(TEXT_SMALL, 5, 136, "  Hands OFF while driving! SKIP (or X) stops the robot.");
    controller.print(0, 0, "Lateral PID Tune");

    // READY button with controller support and highlighting
    UIButton btnReadyLateral = {340, 200, 475, 235, 0x44CC44, "READY", ""};
    
    bool ready = false;
    int countdownSec = 60;
    int lastCountdownSec = -1;  // Track previous value to detect changes
    uint32_t countdownStartTime = pros::millis();
    
    while (!ready && countdownSec > 0) {
        uint32_t elapsedMs = pros::millis() - countdownStartTime;
        countdownSec = 60 - (elapsedMs / 1000);
        
        // Redraw when countdown value changes (every second)
        if (countdownSec != lastCountdownSec) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 160, "Starting in %d s — tap READY  ", countdownSec);
            drawButton(btnReadyLateral);
            
            // Highlight READY button with thick white border
            pros::screen::set_pen(0xFFFFFF);
            for (int i = 0; i < 5; i++) {
                pros::screen::draw_rect(btnReadyLateral.x0 - 5 + i, btnReadyLateral.y0 - 5 + i,
                                       btnReadyLateral.x1 + 5 - i, btnReadyLateral.y1 + 5 - i);
            }
            
            // Help text
            pros::screen::set_pen(0x888888);
            pros::screen::print(TEXT_SMALL, 5, 180, "A=Ready");
            
            lastCountdownSec = countdownSec;
        }
        
        controller.print(1, 0, "Start in %ds | A=Ready", countdownSec);
        
        // Handle A button (READY)
        if (controller.get_digital_new_press(DIGITAL_A)) {
            ready = true;
            pros::delay(300);
            break;
        }
        
        // B starts too
        if (controller.get_digital_new_press(DIGITAL_B)) {
            ready = true;
            pros::delay(300);
            break;
        }
        
        // Handle touchscreen tap on READY button
        if (buttonHit(btnReadyLateral)) {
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
    drainTouch();
    pros::delay(300); // debounce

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
                pros::screen::print(TEXT_MEDIUM, 5, 5, "=== LATERAL PID INPUT ===");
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
            
            controller.print(0, 0, "Lateral PID Input");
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
                    if (inputDecimal("Lateral kP", 0.5, 10.0, workingKP)) {
                        // Return to menu - user selects next field
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kP updated: %.2f",
                                 workingKP);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    pros::delay(500);
                    screenDirty = true;
                } else if (selectedRow == 0 && selectedCol == 1) {
                    if (inputDecimal("Lateral kD", 2.0, 25.0, workingKD)) {
                        // Return to menu - user selects next field
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kD updated: %.2f",
                                 workingKD);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    pros::delay(500);
                    screenDirty = true;
                } else if (selectedRow == 1 && selectedCol == 0) {
                    pidInputComplete = true;
                    drainTouch();
                } else if (selectedRow == 1 && selectedCol == 1) {
                    pidInputComplete = true;
                    drainTouch();
                }
            }
            
            if (controller.get_digital_new_press(DIGITAL_X)) {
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
                    if (inputDecimal("Lateral kP", 0.5, 10.0, workingKP)) {
                        // Return to menu - user selects next field
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kP updated: %.2f",
                                 workingKP);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    screenDirty = true;
                } else if (t.x >= btnEditKD.x0 && t.x <= btnEditKD.x1 && t.y >= btnEditKD.y0 && t.y <= btnEditKD.y1) {
                    if (inputDecimal("Lateral kD", 2.0, 25.0, workingKD)) {
                        // Return to menu - user selects next field
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kD updated: %.2f",
                                 workingKD);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    screenDirty = true;
                } else if (t.x >= btnConfirm.x0 && t.x <= btnConfirm.x1 && t.y >= btnConfirm.y0 && t.y <= btnConfirm.y1) {
                    pidInputComplete = true;
                    drainTouch();
                } else if (t.x >= btnCancel.x0 && t.x <= btnCancel.x1 && t.y >= btnCancel.y0 && t.y <= btnCancel.y1) {
                    pidInputComplete = true;
                    drainTouch();
                }
            }
            
            pros::delay(30);
        }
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
                pros::screen::print(TEXT_MEDIUM, 5, 5, "=== LATERAL PID INPUT ===");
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
            
            controller.print(0, 0, "Lateral PID Input");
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
                    if (inputDecimal("Lateral kP", 0.5, 15.0, workingKP)) {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kP updated: %.2f (was %.2f)",
                                 workingKP, oldKP);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    pros::delay(500);
                    screenDirty = true;
                } else if (selectedRow == 0 && selectedCol == 1) {
                    // Edit kD
                    double oldKD = workingKD;
                    if (inputDecimal("Lateral kD", 0.0, 60.0, workingKD)) {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kD updated: %.2f (was %.2f)",
                                 workingKD, oldKD);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    pros::delay(500);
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
                if (t.x >= btnEditKP.x0 && t.x <= btnEditKP.x1 && t.y >= btnEditKP.y0 && t.y <= btnEditKP.y1) {
                    double oldKP = workingKP;
                    if (inputDecimal("Lateral kP", 0.5, 15.0, workingKP)) {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kP updated: %.2f (was %.2f)",
                                 workingKP, oldKP);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    screenDirty = true;
                    drainTouch();
                } else if (t.x >= btnEditKD.x0 && t.x <= btnEditKD.x1 && t.y >= btnEditKD.y0 && t.y <= btnEditKD.y1) {
                    double oldKD = workingKD;
                    if (inputDecimal("Lateral kD", 0.0, 60.0, workingKD)) {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                 "kD updated: %.2f (was %.2f)",
                                 workingKD, oldKD);
                        logEvent("INPUT_CONFIRMED", 0, workingKP, workingKD, 0, 0, 0, 0, msg);
                    }
                    screenDirty = true;
                    drainTouch();
                } else if (t.x >= btnConfirm.x0 && t.x <= btnConfirm.x1 && t.y >= btnConfirm.y0 && t.y <= btnConfirm.y1) {
                    pidInputComplete = true;
                    drainTouch();
                } else if (t.x >= btnCancel.x0 && t.x <= btnCancel.x1 && t.y >= btnCancel.y0 && t.y <= btnCancel.y1) {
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
    for (int round = 1; round <= MAX_ROUNDS && !done; round++) {
        applyPID();
        
        // Open log file on first round with actual user-selected kP/kD values
        if (round == 1) {
            openLogFile();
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
        }

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5,
            "Round %d/%d   kP=%.2f  kD=%.2f", round, MAX_ROUNDS, workingKP, workingKD);
        pros::screen::print(TEXT_SMALL, 5, 30,
            "Running all %d drive tests...", NUM_TESTS);
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 48,
            "WATCH: Does it go TOO FAR? STOP SHORT? WOBBLE back & forth?");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 63,
            "You will pick a button after all tests finish.");
        controller.print(0, 0, "R%d kP%.1f kD%.1f", round, workingKP, workingKD);
        controller.print(1, 0, "8 tests...");

        double roundAvgErr = 0, roundMaxErr = 0;
        runDriveRound(round, roundAvgErr, roundMaxErr);

        const int measuredTests = (int)roundTestErrors.size();
        if (measuredTests == 0) {
            // Nothing was measured, so an error of 0 here would look like a
            // perfect round. Leave with the original values, like EXIT.
            exited = true;
            workingKP = startKP;
            workingKD = startKD;
            logEvent("ROUND_SKIPPED", round, workingKP, workingKD, 0, 0, 0, 0,
                     "All tests skipped - original values restored");
            break;
        }
        // With most tests skipped the errors are too thin to call tuning finished
        const bool enoughTests = measuredTests * 2 >= NUM_TESTS;

        // Store history
        avgErrHistory[round - 1] = roundAvgErr;
        maxErrHistory[round - 1] = roundMaxErr;
        driftHistory[round - 1] = lastRoundDrift;
        kpHistory[round - 1] = workingKP;
        kdHistory[round - 1] = workingKD;

        // Track best round found so far (Option 3: two-tier selection)
        // Primary criterion: avgErr (lower is better)
        // Secondary criterion: maxErr (lower is better, if avgErr is equal)
        // A round with most tests skipped never beats a properly measured one
        bool lowerError = roundAvgErr < bestErrorFound ||
            (roundAvgErr == bestErrorFound && roundMaxErr < bestMaxErrFound);
        if ((enoughTests && !bestHadEnoughTests) ||
            (enoughTests == bestHadEnoughTests && lowerError)) {
            bestHadEnoughTests = enoughTests;
            bestErrorFound = roundAvgErr;
            bestMaxErrFound = roundMaxErr;
            bestRoundFound = round;
            bestKPFound = workingKP;
            bestKDFound = workingKD;
        }

        // Show round summary and observation prompt
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5,
            "Round %d COMPLETE   kP=%.2f  kD=%.2f", round, workingKP, workingKD);
        pros::screen::print(TEXT_SMALL, 5, 30,
            "%d of %d tests run. Avg err: %.1f\"  Max err: %.1f\"  Drift: %.1f\"",
            measuredTests, NUM_TESTS, roundAvgErr, roundMaxErr, lastRoundDrift);
        
        // Stability status indicator
        bool meetsStability = false;
        if (enoughTests && roundMaxErr < 0.8 && roundAvgErr < 0.4) {
            meetsStability = true;
        } else if (enoughTests && round >= 2 && maxErrHistory[round - 2] < 0.9 && roundMaxErr < 0.9) {
            meetsStability = true;
        } else if (round >= MAX_ROUNDS) {
            meetsStability = true;
        }
        
        if (meetsStability) {
            pros::screen::set_pen(0x44CC44);
            pros::screen::print(TEXT_SMALL, 5, 48,
                "✓ STABLE: Tuning complete, values acceptable");
        } else {
            pros::screen::set_pen(0xFF8844);
            pros::screen::print(TEXT_SMALL, 5, 48,
                "⟳ AUTO-TUNING: System will continue to optimize (Round %d/%d)", round, MAX_ROUNDS);
        }

        if (round >= 2) {
            double prevAvg = avgErrHistory[round - 2];
            bool better = roundAvgErr < prevAvg;
            pros::screen::set_pen(better ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 66,
                "Trend: %.1f\" -> %.1f\"  %s", prevAvg, roundAvgErr,
                better ? "IMPROVING" : "WORSENING");
        }

        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 84, "ACROSS ALL 8 TESTS, WHAT DID YOU SEE MOST?");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 100, "OVER=past target | UNDER=short | OSCIL=wobble/back-forth");
        if (roundOscillationTests > 0) {
            pros::screen::set_pen(0xFF8800);
            pros::screen::print(TEXT_SMALL, 5, 115,
                "** Trajectory detected oscillation in %d/%d tests **",
                roundOscillationTests, NUM_TESTS);
        }

        // ─── HYBRID CLASSIFICATION: Error-Magnitude Weighting + Distance Stratification ────
        // Use the new hybrid approach instead of simple majority voting
        int autoChoice = classifyRoundHybrid(round, roundAvgErr, roundMaxErr, 
                                              roundTestErrors, roundTestDistances);
        
        const char* autoLabel = choiceNames[autoChoice];
        
        // For logging purposes, still generate the vote summary for reference
        int voteCounts[6] = {}; // 0=OVER 1=UNDER 2=OSCIL 3=SLOW 4=AGGRO 5=GOOD
        for (int i = 0; i < NUM_TESTS; i++) {
            if (testVotes[i] >= 0) voteCounts[testVotes[i]]++; // -1 = skipped
        }
        char voteSummary[80];
        snprintf(voteSummary, sizeof(voteSummary),
                 "O:%d U:%d Osc:%d Sl:%d Ag:%d Good:%d",
                 voteCounts[0], voteCounts[1], voteCounts[2],
                 voteCounts[3], voteCounts[4], voteCounts[5]);
        logEvent("AUTO_CLASSIFY", round, workingKP, workingKD, autoChoice + 1,
                 0, 0, roundAvgErr, voteSummary);

        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 84,
            "Position analysis: %s  (%s)", autoLabel, voteSummary);
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 100,
            "Auto-applying in 15s. Controller: U/D/L/R to navigate, A to select, X=auto, B=skip");
        drawButtonArray(buttons, NUM_BUTTONS);

        // Highlight the auto-selected button with thick yellow border
        pros::screen::set_pen(0xFFFF00);
        int ax0 = buttons[autoChoice].x0 - 2;
        int ay0 = buttons[autoChoice].y0 - 2;
        int ax1 = buttons[autoChoice].x1 + 2;
        int ay1 = buttons[autoChoice].y1 + 2;
        for (int i = 0; i < 3; i++) {
            pros::screen::draw_rect(ax0 - i, ay0 - i, ax1 + i, ay1 + i);
        }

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
        bool screenDirty = false;  // Start as false - we'll draw screen once in the loop
        bool countdownScreenDrawn = false;  // Track if countdown screen has been initialized
        
        for (int sec = 15; sec > 0 && choice == -1; sec--) {
            controller.print(0, 0, "R%d [%d,%d] %s", round, selectedRow, selectedCol, autoLabel);
            controller.print(1, 0, "U/D/L/R=Nav A=Sel X=Auto B=Skip");
            
            for (int tick = 0; tick < 20 && choice == -1; tick++) {
                // ─── SCREEN REDRAW (only once at start of countdown loop) ───
                // NOTE: Do NOT erase screen here - it would clear the header text (y=5,30)
                // The header text was already drawn before the countdown loop started
                if (!countdownScreenDrawn) {
                    pros::screen::set_pen(0xFFFFFF);
                    pros::screen::print(TEXT_SMALL, 5, 84,
                        "Position analysis: %s  (%s)", autoLabel, voteSummary);
                    pros::screen::set_pen(0xAAAAAA);
                    pros::screen::print(TEXT_SMALL, 5, 100,
                        "Auto-applying in 15s. Tap a button to override:");
                    drawButtonArray(buttons, NUM_BUTTONS);
                    countdownScreenDrawn = true;
                }
                
                // Update countdown text every second (tick == 0)
                // OR when user navigates (screenDirty = true) - clear old border and redraw
                if (tick == 0 || screenDirty) {
                    // When navigation changes selection, clear old border area and redraw buttons
                    // IMPORTANT: The white selection border extends 5 pixels outside the button bounds
                    // Simply calling drawButtonArray() may not clear this outer border area
                    // So we explicitly fill that region with black before redrawing buttons
                    if (screenDirty) {
                        // Step 1: Clear the outer border region around ALL buttons
                        for (int b = 0; b < NUM_BUTTONS; b++) {
                            UIButton& btn = buttons[b];
                            // Fill 10 pixels outside each button to ensure border is fully cleared
                            pros::screen::set_pen(0x000000);
                            pros::screen::fill_rect(btn.x0 - 10, btn.y0 - 10, 
                                                    btn.x1 + 10, btn.y1 + 10);
                        }
                        // Step 2: Redraw all buttons (this should cover the button area)
                        drawButtonArray(buttons, NUM_BUTTONS);
                    }
                    
                    pros::screen::set_pen(0xFFFFFF);
                    pros::screen::print(TEXT_SMALL, 5, 115,
                        "Applying: %s in %2d s...    ", autoLabel, sec);
                    
                    // Step 3: Draw NEW selection border around currently selected button
                    // This should NOT have any ghost borders from previous selections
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
            choice = autoChoice; // use auto-classification
            logEvent("AUTO_ACCEPTED", round, workingKP, workingKD, choice + 1,
                     0, 0, roundAvgErr, "Auto-classification accepted (no override)");
        } else {
            char overrideDetail[80];
            snprintf(overrideDetail, sizeof(overrideDetail),
                     "User overrode auto=%s with %s", autoLabel, choiceNames[choice]);
            logEvent("USER_OVERRIDE", round, workingKP, workingKD, choice + 1,
                     0, 0, roundAvgErr, overrideDetail);
        }
        pros::delay(300); // debounce

        // Record choice
        choiceHistory[round - 1] = choice;
        choiceCounts[choice]++;
        totalRounds = round;

        // Log operator choice
        double prevKP = workingKP;
        double prevKD = workingKD;
        char choiceDetail[80];
        snprintf(choiceDetail, sizeof(choiceDetail),
                 "Operator selected: %s (button %d)", choiceNames[choice], choice + 1);
        logEvent("OPERATOR_CHOICE", round, workingKP, workingKD, choice + 1,
                 0, 0, roundAvgErr, choiceDetail);

        // Process the choice — 7 observation types
        // Escalation: count consecutive same choices to escalate adjustment
        int consecSame = 1;
        for (int r = round - 2; r >= 0; r--) {
            if (choiceHistory[r] == choice) consecSame++;
            else break;
        }
        bool escalated = (consecSame >= 3); // after 2 rounds of single-param, escalate

        // Proportional step sizes based on round error magnitude
        double kpAdj = latKpStep(roundAvgErr);
        double kdAdj = latKdStep(roundAvgErr);

        // EXIT, or LOOKS GOOD picked by a person, is final: skip the automatic overrides below
        bool finalChoice = (choice == 6) || (userChose && choice == 5);

        // ─── ERROR DEGRADATION DETECTION & RECOVERY ──────────────────
        // CRITICAL: Stop spiral by detecting when error gets worse and reversing course
        if (round >= 2 && !finalChoice) {
            double prevRoundError = avgErrHistory[round - 2];
            double errorIncrease = roundAvgErr - prevRoundError;
            
            // Log error trend
            char trendMsg[128];
            if (errorIncrease > 0.5) {
                snprintf(trendMsg, sizeof(trendMsg),
                         "WORSENING: avg err %.2f→%.2f (+%.2f) - RECOVERY TRIGGERED",
                         prevRoundError, roundAvgErr, errorIncrease);
                logEvent("ERROR_TREND", round, workingKP, workingKD, choice + 1,
                         prevRoundError, roundAvgErr, errorIncrease, trendMsg);
                
                // ERROR DEGRADATION: Reverse last adjustment and force different strategy
                if (round >= 3) {
                    // Restore the gains the previous (better) round ran with
                    workingKP = kpHistory[round - 2];
                    workingKD = kdHistory[round - 2];
                    
                    // Force UNDERSHOOT strategy (opposite of OSCILLATES that caused spiral)
                    if (choice == 2) {  // If OSCILLATES classified, switch to UNDERSHOOT
                        choice = 1;
                        char recoveryMsg[96];
                        snprintf(recoveryMsg, sizeof(recoveryMsg),
                                 "RECOVERY_OVERRIDE: OSCILLATES classification reversed to UNDERSHOOT (error worsening)");
                        logEvent("RECOVERY", round, workingKP, workingKD, 1, 0, 0, 0, recoveryMsg);
                    }
                }
            } else if (errorIncrease > 0.1) {
                snprintf(trendMsg, sizeof(trendMsg),
                         "SLIGHT_WORSENING: avg err %.2f→%.2f (+%.2f)",
                         prevRoundError, roundAvgErr, errorIncrease);
                logEvent("ERROR_TREND", round, workingKP, workingKD, choice + 1,
                         prevRoundError, roundAvgErr, errorIncrease, trendMsg);
            } else {
                snprintf(trendMsg, sizeof(trendMsg),
                         "IMPROVING: avg err %.2f→%.2f (%.2f)",
                         prevRoundError, roundAvgErr, errorIncrease);
                logEvent("ERROR_TREND", round, workingKP, workingKD, choice + 1,
                         prevRoundError, roundAvgErr, errorIncrease, trendMsg);
            }
        }

        // ─── kP/kD RATIO SANITY CHECK ────────────────────────────────
        // CRITICAL: Detect over-damping by monitoring ratio
        const double MAX_RATIO = 8.0;  // Lateral tuning should have kD ≈ 6-8x kP
        double currentRatio = (workingKP > 0.01) ? (workingKD / workingKP) : 999.0;
        
        if (currentRatio > MAX_RATIO && !finalChoice) {
            // Over-damped: system is sluggish
            char ratioMsg[128];
            snprintf(ratioMsg, sizeof(ratioMsg),
                     "HIGH_RATIO: kD/kP=%.1f (>%.1f) - OVER-DAMPED, sluggish approach",
                     currentRatio, MAX_RATIO);
            logEvent("RATIO_WARNING", round, workingKP, workingKD, choice + 1,
                     currentRatio, MAX_RATIO, 0, ratioMsg);
            
            // If ratio is critically high (>10), force UNDERSHOOT to recover
            if (currentRatio > 10.0 && choice == 2) {  // OSCILLATES triggered this spiral
                choice = 1;  // Force UNDERSHOOT strategy instead
                char criticalMsg[96];
                snprintf(criticalMsg, sizeof(criticalMsg),
                         "CRITICAL_RATIO: Overriding OSCILLATES→UNDERSHOOT (ratio=%.1f)",
                         currentRatio);
                logEvent("RATIO_OVERRIDE", round, workingKP, workingKD, 1, 0, 0, 0, criticalMsg);
            }
            
            // Cap kD to prevent it from spiraling further
            if (currentRatio > 12.0) {
                workingKD = workingKP * MAX_RATIO;
                char capMsg[96];
                snprintf(capMsg, sizeof(capMsg),
                         "CAPPED_DAMPING: kD clamped to %.2f (was %2f)",
                         workingKD, currentRatio * workingKP);
                logEvent("RATIO_CLAMP", round, workingKP, workingKD, 0, 0, 0, 0, capMsg);
            }
        }

        // ─── FALLBACK TO BEST ROUND ──────────────────────────────────
        // If we've had 2+ consecutive degradation rounds, revert to best found
        int consecutiveBadRounds = 0;
        if (round >= 2 && avgErrHistory[round - 1] > avgErrHistory[round - 2]) {
            consecutiveBadRounds++;
        }
        if (round >= 3 && avgErrHistory[round - 2] > avgErrHistory[round - 3]) {
            consecutiveBadRounds++;
        }
        
        if (consecutiveBadRounds >= 2 && bestRoundFound > 0 && !finalChoice) {
            // Two consecutive degradations = stuck in wrong direction
            workingKP = bestKPFound;
            workingKD = bestKDFound;
            
            char resetMsg[128];
            snprintf(resetMsg, sizeof(resetMsg),
                     "RESET_TO_BEST: Reverted to Round %d (best=%.2f\") after 2 bad rounds (current=%.2f\")",
                     bestRoundFound, bestErrorFound, roundAvgErr);
            logEvent("RESET_TO_BEST", round, workingKP, workingKD, 5, 0, 0, 0, resetMsg);
            
            // Force UNDERSHOOT approach for recovery
            choice = 1;
        }

        // ─── DECISION MATRIX LOGGING ────────────────────────────────
        // Log decision factors for debugging
        char decisionMatrix[256];
        snprintf(decisionMatrix, sizeof(decisionMatrix),
                 "choice=%s trend=%s ratio=%.1f bestErr=%.2f threshFail=%s",
                 choiceNames[choice],
                 (roundAvgErr > (round >= 2 ? avgErrHistory[round - 2] : 999)) ? "WORSE" : "BETTER",
                 currentRatio,
                 bestErrorFound,
                 "YES");  // Simplified for now
        logEvent("DECISION_MATRIX", round, workingKP, workingKD, choice + 1,
                 roundAvgErr, bestErrorFound, 0, decisionMatrix);

        char actionBuf[96];
        const char* actionMsg = actionBuf;
        switch (choice) {
            case 0: { // OVERSHOOT → intelligent damping strategy with conditional kP reduction
                // Overshoot Root-Cause Analysis
                double pctOver = (roundTestDistances.size() > 0) ? 
                    (roundAvgErr / roundTestDistances.back() * 100.0) : 0;
                
                double kdInc = kdAdj;  // default damping increase
                double kpAdjLocal = 0.0;  // typically no kP adjustment for pure overshoot
                bool isExtremeOvershoot = (roundPeakOvershoot > 3.5);
                bool isAggressiveAccel = (isExtremeOvershoot && roundAvgErr < 1.5);  // peak high, recovered
                
                // Determine root cause and adjust strategy
                if (roundAvgErr < 0.8) {
                    // Mild overshoot: small damping increase
                    kdInc = kdAdj * 0.8;
                } else if (isExtremeOvershoot && !isAggressiveAccel) {
                    // Extreme overshoot that didn't recover: kP is too aggressive
                    kdInc = kdAdj * 1.5;  // Heavy damping boost
                    kpAdjLocal = kpAdj * 0.6;  // Also reduce kP
                } else if (isAggressiveAccel) {
                    // Extreme peak but recovered well: brief aggressive move, standard damping fix
                    kdInc = kdAdj * 1.2;
                } else if (roundAvgErr > 2.0) {
                    // Large overshoot with high final error: very aggressive
                    kdInc = kdAdj * 1.8;  // Maximum damping increase
                    kpAdjLocal = kpAdj * 0.4;  // Reduce kP moderately
                }
                
                // Check if kD is already high; if so, focus on reducing kP instead
                if (workingKD > 25.0 && roundAvgErr > 1.0) {
                    kdInc = kdAdj * 0.6;  // Reduce kD increase (already damped)
                    kpAdjLocal = kpAdj * 0.8;  // Increase kP reduction
                }
                
                // Apply escalation for persistent overshoot (3+ consecutive rounds)
                if (escalated && choice == 0) {
                    kdInc = kdAdj * 2.0;   // Maximum damping
                    kpAdjLocal = kpAdj * 0.8;  // Significant kP reduction
                }
                
                // Apply changes
                workingKD += kdInc;
                if (kpAdjLocal > 0) {
                    workingKP = (workingKP > kpAdjLocal) ? workingKP - kpAdjLocal : 0.3;
                }
                
                const char* kpAdjStr = (kpAdjLocal > 0) ? ", kP reduced" : "";
                snprintf(actionBuf, sizeof(actionBuf),
                         "kD +%.2f%s (err=%.2fin, peak=%.1f, %.0f%% over)",
                         kdInc, kpAdjStr, roundAvgErr, roundPeakOvershoot, pctOver);
                break;
            }
            case 1: { // UNDERSHOOT → intelligent kP adjustment with conditional kD reduction
                // Undershoot Severity Classification
                double pctShort = (roundTestDistances.size() > 0) ? 
                    (roundAvgErr / roundTestDistances.back() * 100.0) : 0;
                
                double kpInc = kpAdj;  // default increase
                double kdAdjLocal = 0.0;  // typically no kD adjustment
                bool hasTimeout = (roundTimeoutTests > 0);
                bool escalatedUndershoot = escalated && (choice == 1);
                
                // Analyze undershoot type and adjust strategy
                if (roundAvgErr < 1.0) {
                    // Mild undershoot: small incremental increase
                    kpInc = kpAdj * 0.7;
                } else if (roundAvgErr > 2.0 && hasTimeout) {
                    // Motion timed out: critical undershoot, boost kP aggressively
                    kpInc = kpAdj * 1.5;
                } else if (roundAvgErr > 2.0) {
                    // Large undershoot: increase kP more aggressively
                    kpInc = kpAdj * 1.2;
                }
                
                // If already well-damped (kD > 15), can reduce kD to free up responsiveness
                if (escalatedUndershoot) {
                    // On escalation (3+ consecutive undershoot), consider reducing damping
                    if (workingKD > 15.0) {
                        kdAdjLocal = kdAdj * 0.4;  // Reduce kD if already damped
                        if (workingKD > kdAdjLocal) {
                            workingKD -= kdAdjLocal;
                        }
                    } else {
                        // kD already low, just increase kP more aggressively
                        kpInc = kpAdj * 1.8;
                    }
                }
                
                // Apply changes with safety clamps
                workingKP += kpInc;
                
                const char* kdAdjStr = (kdAdjLocal > 0) ? ", kD reduced" : "";
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP +%.2f%s (err=%.2fin, %d%% short%s)",
                         kpInc, kdAdjStr, roundAvgErr, (int)pctShort, 
                         hasTimeout ? " [TIMEOUT]" : "");
                break;
            }
            case 2: { // OSCILLATES → intelligent kP/kD adjustment based on severity
                // Oscillation Severity Classification
                double kdMultiplier = 1.5;  // default multiplier
                const char* severityLabel = "Medium";
                
                // Mild oscillation: <2 overshoot peaks, damping might help
                if (roundPeakOvershoot < 2.0 && roundOvershootTests <= 1) {
                    kdMultiplier = 1.2;
                    severityLabel = "Mild";
                }
                // Severe oscillation: many peaks or large magnitude
                else if (roundPeakOvershoot > 3.0 || roundOscillationTests >= 3) {
                    kdMultiplier = 2.0;
                    severityLabel = "Severe";
                }
                
                // Determine root cause and adjust strategy
                double kpRed = kpAdj;
                double kdInc = kdAdj * kdMultiplier;
                
                // If peak overshoot is extreme (>3.5"), kP is likely too aggressive
                if (roundPeakOvershoot > 3.5) {
                    kpRed = kpAdj * 1.5;  // Reduce kP more aggressively
                }
                // If kD is already high (>20), focus on reducing kP instead of increasing kD
                else if (workingKD > 20.0) {
                    kpRed = kpAdj * 0.75;  // Increase kP reduction
                    kdInc = kdAdj * 0.7;   // Reduce kD increase (already damped)
                }
                
                // Apply escalation if persistent oscillation (3+ consecutive rounds)
                if (escalated && choice == 2) {
                    kpRed = kpAdj * 2.0;   // Double kP reduction on escalation
                    kdInc = kdAdj * 2.5;   // Maximum damping boost
                    severityLabel = "SEVERE (ESCALATED)";
                }
                
                // Apply changes with safety clamps
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : 0.3;
                workingKD += kdInc;
                
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP -%.2f, kD +%.2f (%s: peak=%.1f\", %d tests, err=%.2fin)",
                         kpRed, kdInc, severityLabel, roundPeakOvershoot, 
                         roundOscillationTests, roundAvgErr);
                break;
            }
            case 3: { // TOO SLOW → increase kP, decrease kD (proportional)
                workingKP += kpAdj;
                double kdRed = kdAdj * 0.5;
                if (workingKD > kdRed) workingKD -= kdRed;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP +%.2f, kD -%.2f (err=%.2fin, speed up)",
                         kpAdj, kdRed, roundAvgErr);
                break;
            }
            case 4: { // TOO AGGRESSIVE → decrease kP, increase kD (small proportional)
                double kpRed = kpAdj * 0.5;
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                workingKD += kdAdj * 0.5;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP -%.2f, kD +%.2f (err=%.2fin, smoother)",
                         kpRed, kdAdj * 0.5, roundAvgErr);
                break;
            }
            case 5: { // LOOKS GOOD → check stability criteria before completing
                // Stability check: only complete if error metrics are within acceptable bounds
                // OR if we've had 2+ consecutive rounds with maxErr under 0.8"
                bool meetsStabilityGoal = userChose;  // the operator's decision is final
                
                // Primary goal: maxErr < 0.8" with avgErr < 0.4"
                if (enoughTests && roundMaxErr < 0.8 && roundAvgErr < 0.4) {
                    meetsStabilityGoal = true;
                }
                
                // Secondary goal: 2+ consecutive rounds with maxErr < 0.9"
                if (enoughTests && round >= 2 && maxErrHistory[round - 2] < 0.9 && roundMaxErr < 0.9) {
                    meetsStabilityGoal = true;
                }
                
                accepted = meetsStabilityGoal;
                
                // Tertiary goal: reached max rounds, use best round found
                if (round >= MAX_ROUNDS) {
                    meetsStabilityGoal = true;
                }
                
                if (meetsStabilityGoal) {
                    done = true;
                    actionMsg = accepted ? "TUNING COMPLETE - values accepted"
                                         : "MAX ROUNDS - using best round";
                } else if (!enoughTests) {
                    // Looks good so far, but do not adjust on so few tests
                    snprintf(actionBuf, sizeof(actionBuf),
                             "KEPT: only %d of %d tests run, repeating with the same values",
                             measuredTests, NUM_TESTS);
                } else {
                    // Force continuation: auto-select adjustment based on error pattern
                    // If maxErr is high, select OVERSHOOT; if avgErr is low, we're close
                    if (roundMaxErr > 1.0) {
                        // Still overshooting badly, increase damping
                        choice = 0;  // Treat as OVERSHOOT
                        workingKD += latKdStep(roundAvgErr);
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "AUTO-CONT: maxErr=%.2f too high, kD +%.2f (continue tuning)",
                                 roundMaxErr, latKdStep(roundAvgErr));
                    } else if (roundAvgErr > 0.5) {
                        // Average error still too high, increase overall responsiveness
                        choice = 1;  // Treat as UNDERSHOOT
                        workingKP += latKpStep(roundAvgErr) * 0.5;
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "AUTO-CONT: avgErr=%.2f too high, kP +%.2f (continue tuning)",
                                 roundAvgErr, latKpStep(roundAvgErr) * 0.5);
                    } else {
                        // Errors are good but not stable yet, fine-tune
                        choice = 4;  // Treat as TOO AGGRESSIVE (smooth it out)
                        workingKP = (workingKP > latKpStep(roundAvgErr) * 0.3) ? 
                                    workingKP - latKpStep(roundAvgErr) * 0.3 : workingKP;
                        workingKD += latKdStep(roundAvgErr) * 0.3;
                        snprintf(actionBuf, sizeof(actionBuf),
                                 "AUTO-CONT: Fine-tuning for stability (avg=%.2f, max=%.2f)",
                                 roundAvgErr, roundMaxErr);
                    }
                    
                    // Clamp values
                    if (workingKP < 0.3) workingKP = 0.3;
                    if (workingKP > 15.0) workingKP = 15.0;
                    if (workingKD < 0.0) workingKD = 0.0;
                    if (workingKD > 60.0) workingKD = 60.0;
                    
                    logEvent("AUTO_CONTINUE", round, workingKP, workingKD, choice + 1,
                             roundAvgErr, roundMaxErr, 0, actionBuf);
                }
                break;
            }
            case 6: // EXIT → quit, restore originals
                done = true;
                exited = true;
                workingKP = startKP;
                workingKD = startKD;
                actionMsg = "EXIT - original values restored";
                break;
        }

        // Clamp values
        if (workingKP < 0.3) workingKP = 0.3;
        if (workingKP > 15.0) workingKP = 15.0;
        if (workingKD < 0.0) workingKD = 0.0;
        if (workingKD > 60.0) workingKD = 60.0;

        // Log action
        char actionDetail[128];
        snprintf(actionDetail, sizeof(actionDetail),
                 "%s | kP: %.2f->%.2f | kD: %.2f->%.2f | consec=%d",
                 actionMsg, prevKP, workingKP, prevKD, workingKD, consecSame);
        logEvent("ACTION_TAKEN", round, workingKP, workingKD, choice + 1,
                 prevKP, workingKP, prevKD, actionDetail);

        if (escalated) {
            char escDetail[80];
            snprintf(escDetail, sizeof(escDetail),
                     "ESCALATED after %d consecutive %s - now adjusting both kP and kD",
                     consecSame, choiceNames[choice]);
            logEvent("ESCALATION", round, workingKP, workingKD, choice + 1,
                     prevKP, workingKP, 0, escDetail);
        }

        // ─── PATTERN ANALYSIS (after round 2+) ─────────────────────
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
                         "STUCK: Same observation (%s) 3x - step sizes may be too small",
                         stuckType);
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
            if (ratio > 6.0) {
                snprintf(insight, sizeof(insight),
                         "HIGH_RATIO: kD/kP=%.1f (>6.0) - over-damped, slow approach", ratio);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, ratio, 0, 0, insight);
            } else if (ratio < 1.0) {
                snprintf(insight, sizeof(insight),
                         "LOW_RATIO: kD/kP=%.1f (<1.0) - under-damped, expect oscillation", ratio);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, ratio, 0, 0, insight);
            }

            if (workingKP <= 0.3 || workingKP >= 15.0 || workingKD >= 60.0) {
                snprintf(insight, sizeof(insight),
                         "CLAMP_HIT: kP=%.2f kD=%.2f reached limit", workingKP, workingKD);
                logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0, insight);
            }

            // Plateau detection: error stable + same choice
            if (round >= 2 && choiceHistory[round-1] == choiceHistory[round-2]) {
                double pctChange = (prevAvg > 0.01)
                    ? std::fabs(currAvg - prevAvg) / prevAvg * 100.0 : 0;
                if (pctChange < 15.0) {
                    snprintf(insight, sizeof(insight),
                             "PLATEAU: Error stable (%.1f%% change) with same choice (%s) - near step-size limit",
                             pctChange, choiceNames[choiceHistory[round-1]]);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, pctChange, 0, 0, insight);
                }
            }

            // Diminishing returns
            if (round >= 3 && improving) {
                double prevImprovement = avgErrHistory[round-3] - avgErrHistory[round-2];
                double currImprovement = prevAvg - currAvg;
                if (prevImprovement > 0 && currImprovement > 0 &&
                    currImprovement < prevImprovement * 0.5) {
                    snprintf(insight, sizeof(insight),
                             "DIMINISHING_RETURNS: Improvement shrinking (%.2f->%.2f) - approaching optimal",
                             prevImprovement, currImprovement);
                    logEvent("INSIGHT", round, workingKP, workingKD, 0,
                             prevImprovement, currImprovement, 0, insight);
                }
            }

            // Oscillation cross-round analysis
            if (roundOscillationTests > 0 && choice == 2) {
                // Current round had oscillation AND user/auto chose OSCILLATES
                double ratio = workingKP > 0.01 ? workingKD / workingKP : 999.0;
                snprintf(insight, sizeof(insight),
                         "OSCILLATION_CONFIRMED: %d/%d tests oscillated. kD/kP=%.1f. "
                         "Need more damping or less gain.",
                         roundOscillationTests, NUM_TESTS, ratio);
                logEvent("INSIGHT", round, workingKP, workingKD, 0,
                         (double)roundOscillationTests, ratio, roundPeakOvershoot, insight);
            }
            // Oscillation detected by trajectory but user chose differently
            if (roundOscillationTests >= 3 && choice != 2) {
                snprintf(insight, sizeof(insight),
                         "OSCILLATION_MISMATCH: %d/%d tests showed oscillation in trajectory "
                         "but classified as %s - check if robot wobbles near target",
                         roundOscillationTests, NUM_TESTS, choiceNames[choice]);
                logEvent("INSIGHT", round, workingKP, workingKD, 0,
                         (double)roundOscillationTests, 0, 0, insight);
            }

            // Monotonic trend check
            if (round >= 4) {
                bool allImproving = true, allWorsening = true;
                for (int r = 1; r < round; r++) {
                    if (avgErrHistory[r] >= avgErrHistory[r-1]) allImproving = false;
                    if (avgErrHistory[r] <= avgErrHistory[r-1]) allWorsening = false;
                }
                if (allImproving) {
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0,
                             "MONOTONIC_IMPROVE: Error has decreased every round - great progress");
                } else if (allWorsening) {
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0,
                             "MONOTONIC_WORSEN: Error has increased every round - something is fundamentally wrong");
                }
            }

            // Persistent drift warning (lateral-specific)
            if (round >= 2 && driftHistory[round-1] > 1.0 && driftHistory[round-2] > 1.0) {
                snprintf(insight, sizeof(insight),
                         "PERSISTENT_DRIFT: %.1f\" and %.1f\" lateral drift in last 2 rounds - angular PID or alignment issue",
                         driftHistory[round-2], driftHistory[round-1]);
                logEvent("INSIGHT", round, workingKP, workingKD, 0,
                         driftHistory[round-1], driftHistory[round-2], 0, insight);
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

            // Show adjustment history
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
                    "  Error trend: %.1f\" -> %.1f\"  %s",
                    prevAvg, currAvg, better ? "IMPROVING" : "WORSENING");
            }

            // Clear, bold repositioning instructions
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 90, ">>> BEFORE NEXT ROUND (8 tests with kP=%.2f kD=%.2f):",
                                workingKP, workingKD);
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 105,
                "  1. PICK UP the robot");
            pros::screen::print(TEXT_SMALL, 5, 118,
                "  2. Place it back on your TAPE MARK");
            pros::screen::print(TEXT_SMALL, 5, 131,
                "  3. Point it STRAIGHT ahead (same direction!)");
            pros::screen::print(TEXT_SMALL, 5, 144,
                "  4. Set it down gently, HANDS OFF");
            controller.print(0, 0, "kP%.2f kD%.2f", workingKP, workingKD);

            skipFirstTest = waitReadyOrSkip(165, "Next round", 60);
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

    // ─── SESSION SUMMARY LOG ────────────────────────────────────────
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
        char errHist[128];
        snprintf(errHist, sizeof(errHist),
                 "kP=%.2f kD=%.2f avg_err=%.2f max_err=%.2f drift=%.2f choice=%s",
                 kpHistory[i], kdHistory[i], avgErrHistory[i], maxErrHistory[i],
                 driftHistory[i], choiceNames[choiceHistory[i]]);
        logEvent("HISTORY", i + 1, kpHistory[i], kdHistory[i], choiceHistory[i],
                 driftHistory[i], 0, avgErrHistory[i], errHist);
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

    // ─── ADVANCED SESSION ANALYSIS ──────────────────────────────────
    // Best round identification
    if (totalRounds >= 1) {
        int bestRound = 0;
        double bestErr = avgErrHistory[0];
        for (int i = 1; i < totalRounds; i++) {
            if (avgErrHistory[i] < bestErr) { bestErr = avgErrHistory[i]; bestRound = i; }
        }
        char bestDetail[128];
        snprintf(bestDetail, sizeof(bestDetail),
                 "Round %d had lowest avg error %.2f in with kP=%.2f kD=%.2f",
                 bestRound + 1, bestErr, kpHistory[bestRound], kdHistory[bestRound]);
        logEvent("BEST_ROUND", bestRound + 1, kpHistory[bestRound], kdHistory[bestRound],
                 0, 0, 0, bestErr, bestDetail);
    }

    // Convergence check: last 3 rounds within 20% of each other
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
    }

    // Error volatility (standard deviation)
    if (totalRounds >= 3) {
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

    // Drift summary (lateral-specific)
    if (totalRounds >= 2) {
        double avgDrift = 0, maxDrift = 0;
        for (int i = 0; i < totalRounds; i++) {
            avgDrift += driftHistory[i];
            if (driftHistory[i] > maxDrift) maxDrift = driftHistory[i];
        }
        avgDrift /= totalRounds;
        char driftDetail[80];
        snprintf(driftDetail, sizeof(driftDetail),
                 "avg_drift=%.2f max_drift=%.2f %s",
                 avgDrift, maxDrift, maxDrift > 2.0 ? "HIGH_DRIFT" : "ACCEPTABLE");
        logEvent("DRIFT_SUMMARY", totalRounds, workingKP, workingKD, 0,
                 avgDrift, maxDrift, 0, driftDetail);
        if (maxDrift > 2.0) {
            logEvent("RECOMMENDATION", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                     "High lateral drift detected. Tune angular PID first, or check wheel alignment.");
        }
    }

    // Exhausted warning
    if (totalRounds >= MAX_ROUNDS && !exited && choiceCounts[5] == 0) {
        logEvent("WARNING", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                 "EXHAUSTED: Hit max rounds without LOOKS_GOOD. May need different starting values or manual tuning.");
    }

    // Operator consistency warning
    {
        int usedTypes = 0;
        for (int i = 0; i < NUM_BUTTONS - 1; i++) {
            if (choiceCounts[i] > 0) usedTypes++;
        }
        if (usedTypes >= 4 && totalRounds >= 4) {
            char warnDetail[80];
            snprintf(warnDetail, sizeof(warnDetail),
                     "%d different observations across %d rounds - operator may be uncertain",
                     usedTypes, totalRounds);
            logEvent("OPERATOR_WARNING", totalRounds, workingKP, workingKD, 0,
                     (double)usedTypes, 0, 0, warnDetail);
        }
    }

    // kP/kD trajectory summary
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

    // ─── FINAL SCREEN ───────────────────────────────────────────────
    pros::screen::erase();
    if (exited) {
        pros::screen::set_pen(0xFF8800);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "=== LATERAL PID TUNING EXITED ===");
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 5, 30, "Original values RESTORED: kP=%.2f  kD=%.2f",
                            workingKP, workingKD);
    } else {
        pros::screen::set_pen(0x44CC44);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "=== LATERAL PID TUNING COMPLETE ===");
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 30, "FINAL: kP = %.2f   kD = %.2f", workingKP, workingKD);
    }
    pros::screen::print(TEXT_SMALL, 5, 55, "Started: kP=%.2f kD=%.2f", startKP, startKD);
    pros::screen::print(TEXT_SMALL, 5, 70,
        "Rounds: %d | Over:%d Under:%d Osc:%d Slow:%d Aggro:%d",
        totalRounds, choiceCounts[0], choiceCounts[1], choiceCounts[2],
        choiceCounts[3], choiceCounts[4]);

    if (totalRounds >= 1) {
        // Show best round information
        double lastErr = avgErrHistory[totalRounds - 1];
        double bestToCurrent = lastErr - bestErrorFound;
        
        if (usedBestRound) {
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 88,
                "Not accepted: using BEST round %d (err=%.2f\")",
                bestRoundFound, bestErrorFound);
        } else if (bestToCurrent > 0.1) {
            // Current is significantly worse than best round
            pros::screen::set_pen(0xFF6600);  // Orange warning
            pros::screen::print(TEXT_SMALL, 5, 88,
                "BEST: Round %d (kP=%.2f kD=%.2f err=%.2f\")",
                bestRoundFound, bestKPFound, bestKDFound, bestErrorFound);
            pros::screen::print(TEXT_SMALL, 5, 103,
                "WARNING: Current %.2f\" worse (+%.2f\")",
                lastErr, bestToCurrent);
        } else if (totalRounds >= 2) {
            // Show comparison of best vs current
            pros::screen::set_pen(0x44CC44);  // Green
            pros::screen::print(TEXT_SMALL, 5, 88,
                "BEST R%d (kP=%.2f kD=%.2f err=%.2f\") | Current R%d (%.2f\")",
                bestRoundFound, bestKPFound, bestKDFound, bestErrorFound,
                totalRounds, lastErr);
        } else {
            // Only 1 round, show best = current
            pros::screen::set_pen(0x44CC44);
            pros::screen::print(TEXT_SMALL, 5, 88,
                "BEST: Round %d (kP=%.2f kD=%.2f err=%.2f\")",
                bestRoundFound, bestKPFound, bestKDFound, bestErrorFound);
        }
    }

    pros::screen::set_pen(0xFFFF00);
    pros::screen::print(TEXT_SMALL, 5, 108,
        "kD/kP ratio: %.1f  %s", workingKD / workingKP,
        (workingKD / workingKP > 1.5 && workingKD / workingKP < 5.0) ? "(healthy)" : "(check log)");

    pros::screen::set_pen(0xFFFFFF);
    if (!exited) {
        pros::screen::print(TEXT_SMALL, 5, 130,
            "UPDATE drive.cpp lateral_controller with these values!");
    }
    pros::screen::print(TEXT_SMALL, 5, 148, "Full log: %s", mainLogFilename);
    pros::screen::print(TEXT_SMALL, 5, 166, "Values active in RAM until power cycle.");

    controller.print(0, 0, "%s kP%.2f kD%.2f", exited ? "EXIT" : "DONE", workingKP, workingKD);
    controller.print(1, 0, exited ? "Values restored" : "Update drive.cpp!");

    // ─── CLEANUP: Close all open files ───────────────────────────────
    // Close trajectory files
    for (int i = 0; i < NUM_TESTS; i++) {
        if (trajFiles[i]) {
            fflush(trajFiles[i]);
            fclose(trajFiles[i]);
            trajFiles[i] = nullptr;
        }
    }
    
    // Close main log file
    if (lf) {
        fflush(lf);
        fclose(lf);
        lf = nullptr;
    }
}
