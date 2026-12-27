#include "main.h"
#include "drive.h"
#include "pistonmechs.h"
#include "motormechs.h"
#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include <ctime>

void reverse(){
    I1.move_velocity(600);
    I2.move_velocity(600);
    pros::delay(200);
    I1.move_velocity(-600);
    I2.move_velocity(-600);
    pros::delay(200);
    I1.move_velocity(600);
    I2.move_velocity(600);
    pros::delay(200);
    I1.move_velocity(-600);
    I2.move_velocity(-600);

}


// Shared file between poseLogger (1 Hz) and motion wrappers (start/end only).
static FILE* logFile = nullptr;
static int moveCounter = 0; // sequential move number for easy correlation

void openLog() {
    if (logFile) return;
    int suffix = 1000 + (rand() % 9000);
    char filename[64];
    snprintf(filename, sizeof(filename), "/usd/auton_%04d.csv", suffix);
    logFile = fopen(filename, "w");
    if (logFile) {
        fprintf(logFile, "time_ms,type,#,target,timeout,params,pose,error,elapsed_ms\n");
    } else {
        pros::screen::print(TEXT_MEDIUM, 6, "Log: No SD card!");
    }
    moveCounter = 0;
}

void closeLog() {
    if (logFile) { fflush(logFile); fclose(logFile); logFile = nullptr; }
}

// Wrapper: logged moveToPoint
void logMove(float x, float y, int timeout, lemlib::MoveToPointParams params = {}) {
    int id = ++moveCounter;
    lemlib::Pose before = chassis.getPose();
    uint32_t t0 = pros::millis();

    if (logFile) {
        fprintf(logFile, "%lu,MOVE_START,%d,\"(%.1f,%.1f)\",%d,\"fwd=%d maxSpd=%.0f minSpd=%.0f\",\"(%.2f,%.2f,%.2f)\",,\n",
            (unsigned long)t0, id, x, y, timeout,
            (int)params.forwards, params.maxSpeed, params.minSpeed,
            before.x, before.y, before.theta);
    }

    chassis.moveToPoint(x, y, timeout, params, false); // async=false: block until done

    lemlib::Pose after = chassis.getPose();
    uint32_t t1 = pros::millis();
    float distErr = std::sqrt((after.x - x) * (after.x - x) + (after.y - y) * (after.y - y));
    bool timedOut = (t1 - t0) >= (uint32_t)timeout;

    if (logFile) {
        fprintf(logFile, "%lu,MOVE_END,%d,\"(%.1f,%.1f)\",%d,\"%s\",\"(%.2f,%.2f,%.2f)\",%.2f,%lu\n",
            (unsigned long)t1, id, x, y, timeout,
            timedOut ? "TIMEOUT" : "SETTLED",
            after.x, after.y, after.theta,
            distErr, (unsigned long)(t1 - t0));
    }
}

// Wrapper: logged turnToHeading
void turnToHeadingWithCorrection(float theta, int timeout, lemlib::TurnToHeadingParams params = {}) {
    int id = ++moveCounter;
    lemlib::Pose before = chassis.getPose();
    uint32_t t0 = pros::millis();

    if (logFile) {
        fprintf(logFile, "%lu,TURN_START,%d,%.1f,%d,\"maxSpd=%d minSpd=%d\",\"(%.2f,%.2f,%.2f)\",,\n",
            (unsigned long)t0, id, theta, timeout,
            params.maxSpeed, params.minSpeed,
            before.x, before.y, before.theta);
    }

    chassis.turnToHeading(theta, timeout, params, false); // async=false: block until done

    lemlib::Pose after = chassis.getPose();
    uint32_t t1 = pros::millis();
    float angErr = std::fabs(after.theta - theta);
    if (angErr > 180) angErr = 360 - angErr;
    bool timedOut = (t1 - t0) >= (uint32_t)timeout;

    if (logFile) {
        fprintf(logFile, "%lu,TURN_END,%d,%.1f,%d,\"%s\",\"(%.2f,%.2f,%.2f)\",%.2f,%lu\n",
            (unsigned long)t1, id, theta, timeout,
            timedOut ? "TIMEOUT" : "SETTLED",
            after.x, after.y, after.theta,
            angErr, (unsigned long)(t1 - t0));
    }

    // Auto-correct: if error > 1°, retry once with a shorter timeout
    if (angErr > 1.0f) {
        uint32_t t2 = pros::millis();
        if (logFile) {
            fprintf(logFile, "%lu,TURN_RETRY,%d,%.1f,%d,\"err=%.2f\",\"(%.2f,%.2f,%.2f)\",,\n",
                (unsigned long)t2, id, theta, 500,
                angErr, after.x, after.y, after.theta);
        }

        chassis.turnToHeading(theta, 500, params, false);

        lemlib::Pose corrected = chassis.getPose();
        uint32_t t3 = pros::millis();
        float corrErr = std::fabs(corrected.theta - theta);
        if (corrErr > 180) corrErr = 360 - corrErr;
        bool corrTimedOut = (t3 - t2) >= 500;

        if (logFile) {
            fprintf(logFile, "%lu,TURN_RETRY_END,%d,%.1f,%d,\"%s\",\"(%.2f,%.2f,%.2f)\",%.2f,%lu\n",
                (unsigned long)t3, id, theta, 500,
                corrTimedOut ? "TIMEOUT" : "SETTLED",
                corrected.x, corrected.y, corrected.theta,
                corrErr, (unsigned long)(t3 - t2));
        }
    }
}

void oldskillsAuton() {
    R1.set_brake_mode(MOTOR_BRAKE_HOLD);
	R2.set_brake_mode(MOTOR_BRAKE_HOLD);
	R3.set_brake_mode(MOTOR_BRAKE_HOLD);

	L1.set_brake_mode(MOTOR_BRAKE_HOLD);
	L2.set_brake_mode(MOTOR_BRAKE_HOLD);
	L3.set_brake_mode(MOTOR_BRAKE_HOLD);
    
    chassis.setPose(0, 0, 0);

    I1.move_velocity(-600);
    I2.move_velocity(-600);


    chassis.moveToPoint(0, 32, 1000);
    pros::delay(500);
    matchLoader.toggle();
    turnToHeadingWithCorrection(90, 1000);
    chassis.moveToPoint(12.50, 33, 2000,{.maxSpeed=70}); //goes to matchloader 1 
    pros::delay(1000);
    chassis.moveToPoint(12, 33, 2000,{.maxSpeed=80});
    pros::delay(500);
    chassis.moveToPoint(-2,33, 1500,{.forwards=false});
    turnToHeadingWithCorrection(135,1500,{.maxSpeed=70}); 
    matchLoader.toggle();
    chassis.moveToPoint(-18, 46, 1500,{.forwards=false});
    turnToHeadingWithCorrection(85,1000);
    chassis.moveToPoint(-90,47,5000,{.forwards=false,.maxSpeed=90});// goes from matchloader 1 to scoring
    turnToHeadingWithCorrection(0,1000);
    chassis.moveToPoint(-90,34,1500,{.forwards=false});  
    turnToHeadingWithCorrection(-90,1000);
    chassis.moveToPoint(-76,34,1500,{.forwards=false,.maxSpeed=80}); //scores matchloader 1
    matchLoader.toggle();
    pros::delay(1000);
    hood.toggle();
    pros::delay(1500);
    turnToHeadingWithCorrection(-90,1000);
    //lemlib::Pose p = chassis.getPose();
    //turnToHeadingWithCorrection(-90,1000);
    //double correctedAngle = correctAngleFromDistanceSensor(p.theta, 'R');
    chassis.moveToPoint(-110,34,1500,{.maxSpeed=90}); //goes to matchloader 2
    pros::delay(500);
    hood.toggle();
    pros::delay(500);
    chassis.turnToHeading(-85,1000);
    chassis.turnToHeading(-95,1000);
    chassis.turnToHeading(-90,1000);
    chassis.moveToPoint(-110,34,1500,{.maxSpeed=80});
    pros::delay(1000);
    chassis.moveToPoint(-76,34,1500,{.forwards=false,.maxSpeed=70});//scores matchloader 2
    matchLoader.toggle();
    pros::delay(1500);
    hood.toggle();
    pros::delay(1000);
    lemlib::Pose p = chassis.getPose();
    chassis.setPose(p.x,p.y,-90);
    pros::delay(2500);
    chassis.moveToPoint(-90,34,1500);
    turnToHeadingWithCorrection(180,1500,{.maxSpeed=1070});
    pros::delay(1000);
    chassis.moveToPoint(-95,-63,5000,{.maxSpeed=90});
    matchLoader.toggle();
    turnToHeadingWithCorrection(-90,1000);
    hood.toggle();;
    chassis.moveToPoint(-109.5,-62,1500,{.maxSpeed=70});//goes to matchloader 3
    pros::delay(1000);
    chassis.moveToPoint(-110,-62,1500);
    pros::delay(1000);
    chassis.moveToPoint(-95,-63,1500,{.forwards = false});
    turnToHeadingWithCorrection(-45,1000);
    matchLoader.toggle();
    //CHANGED
    chassis.moveToPoint(-82, -76, 2500,{.forwards = false,.maxSpeed=100});//goes from matchloader 3 to scoring
    turnToHeadingWithCorrection(-95,3000);
    chassis.moveToPoint(-6,-73, 5000,{.forwards = false,.maxSpeed=100});
    turnToHeadingWithCorrection(-5,1000);
    chassis.moveToPoint(-7,-61,1500,{.maxSpeed=100});
    turnToHeadingWithCorrection(95,2000,{.maxSpeed=100});
    //CHANGED
    chassis.moveToPoint(-24.5,-62,1500,{.forwards=false,.maxSpeed=100}); //scores matchloader 3
    pros::delay(1000);
    hood.toggle();
    matchLoader.toggle();
    pros::delay(3000);    
    chassis.moveToPoint(13,-60.5,1500,{.maxSpeed=70});//gets matchloader 4
    hood.toggle();
    pros::delay(1000);
    chassis.moveToPoint(13, -63, 2000,{.maxSpeed=70});
    pros::delay(500);
    chassis.moveToPoint(-24.5,-63, 1500,{.forwards=false,.maxSpeed=60});// scores matchloader 4
    pros::delay(1000);
    hood.toggle();
    pros::delay(3000);
    //Parking has seperate function, called parking();
    //parking will only work if everything else is working    
}




void skillsAuton(){
    chassis.setPose(0, 0, 0);
}













void RightSideAlternate() {
    R1.set_brake_mode(MOTOR_BRAKE_HOLD);
	R2.set_brake_mode(MOTOR_BRAKE_HOLD);
	R3.set_brake_mode(MOTOR_BRAKE_HOLD);

	L1.set_brake_mode(MOTOR_BRAKE_HOLD);
	L2.set_brake_mode(MOTOR_BRAKE_HOLD);
	L3.set_brake_mode(MOTOR_BRAKE_HOLD);

    //Auton Six balls start - removed middle scoring for now.
    chassis.setPose(0, 0, 0);
    I1.move_velocity(-600);
    I2.move_velocity(-600);
    chassis.turnToHeading(11.34, 700);
    chassis.moveToPoint(5.42, 25.8, 1000,{.maxSpeed=70});
    pros::delay(500);
    matchLoader.toggle();
    pros::delay(500);
    chassis.turnToHeading(138.5, 800);
    pros::delay(500);
    chassis.moveToPoint(24.82, 5.50, 3000,{.maxSpeed=70});
    chassis.turnToHeading(180, 700);
    chassis.moveToPoint(22, -7.75, 1000,{.maxSpeed=70});
    pros::delay(500);
    chassis.moveToPoint(22, 27.12, 3000,{.forwards=false,.maxSpeed=70});
    pros::delay(700);
    hood.toggle();
    pros::delay(2000);
    chassis.moveToPoint(22.82, 22.12, 3000,{.maxSpeed=127});
    hood.toggle();
    chassis.moveToPoint(22.82, 27.12, 3000,{.forwards=false,.maxSpeed=127});
}




void lateralPIDTuning() {

    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 2000);
    pros::delay(1000);
    chassis.tank(-127,-127);
    
}

void angularPIDTuning() {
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
//   2. Runs a 4×90° turn test (90→180→270→0).
//   3. Shows 4 touchscreen buttons with observations:
//        [1] Overshoots     → kD increased by 2.0
//        [2] Undershoots    → kP increased by 0.5
//        [3] Oscillates     → kP decreased by 0.5, kD increased by 3.0
//        [4] Looks Good!    → Locks values and exits
//   4. After the operator taps a button, the code adjusts the PID,
//      shows 60s countdown (to reposition robot), and re-runs.
//   5. Repeats until operator selects "Looks Good!" or 10 rounds.
//
// MANUAL STEPS:
//   1. Place robot on flat field with room to spin 360°.
//   2. Run this function from autonomous().
//   3. After each round, WATCH the robot's turn behavior.
//   4. TAP the button on the brain screen matching your observation.
//   5. During the 60s countdown, move robot back to start position.
//   6. Final kP/kD are displayed on screen — update drive.cpp.
//
// TOUCHSCREEN LAYOUT (480×240 brain screen):
//   ┌──────────────────────────────────────────────────┐
//   │  Status text / PID values / error data  (top)    │
//   │                                                  │
//   │  ┌──────────┐ ┌──────────┐ ┌──────────┐ ┌──────┐│
//   │  │1.OVER-   │ │2.UNDER-  │ │3.OSCIL-  │ │4.GOOD││
//   │  │ SHOOT    │ │ SHOOT    │ │ LATES    │ │  !   ││
//   │  └──────────┘ └──────────┘ └──────────┘ └──────┘│
//   └──────────────────────────────────────────────────┘
// ═══════════════════════════════════════════════════════════════════════

void guidedAngularPIDTuning() {
    // --- Open log file ---
    FILE* af = fopen("/usd/angular_pid_tune.csv", "w");
    if (af) {
        fprintf(af, "timestamp_ms,event_type,round,kP,kD,step,target_deg,actual_deg,error_deg,detail\n");
    }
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

    // Working copies of PID values (start from current settings)
    double workingKP = angular_controller.kP;
    double workingKD = angular_controller.kD;
    double startKP = workingKP;
    double startKD = workingKD;

    logEvent("SESSION_START", 0, workingKP, workingKD, 0, 0, 0, 0,
             "Interactive angular PID tuning session started");

    // Adjustment step sizes
    // Proportional step sizing based on error magnitude
    // Angular error is in degrees. Under ~2 deg is good, 2-5 is moderate, >5 is large.
    auto angKpStep = [](double avgErr) -> double {
        // Bigger error → bigger kP step (0.15 for tiny error, up to 1.0 for large)
        if (avgErr < 1.5) return 0.15;
        if (avgErr < 3.0) return 0.25 + (avgErr - 1.5) * 0.10;  // 0.25-0.40
        if (avgErr < 6.0) return 0.40 + (avgErr - 3.0) * 0.10;  // 0.40-0.70
        return 0.70 + std::min((avgErr - 6.0) * 0.05, 0.30);    // 0.70-1.00
    };
    auto angKdStep = [](double avgErr) -> double {
        // Bigger error → bigger kD step (0.5 for tiny error, up to 4.0 for large)
        if (avgErr < 1.5) return 0.5;
        if (avgErr < 3.0) return 1.0 + (avgErr - 1.5) * 0.33;    // 1.0-1.5
        if (avgErr < 6.0) return 1.5 + (avgErr - 3.0) * 0.50;    // 1.5-3.0
        return 3.0 + std::min((avgErr - 6.0) * 0.25, 1.0);       // 3.0-4.0
    };
    constexpr int MAX_ROUNDS = 10;
    constexpr int NUM_BUTTONS = 7;

    // History tracking for pattern analysis
    int choiceHistory[MAX_ROUNDS] = {};
    double avgErrHistory[MAX_ROUNDS] = {};
    double maxErrHistory[MAX_ROUNDS] = {};
    double kpHistory[MAX_ROUNDS] = {};
    double kdHistory[MAX_ROUNDS] = {};
    int totalRounds = 0;
    int choiceCounts[NUM_BUTTONS] = {};
    const char* choiceNames[NUM_BUTTONS] = {
        "OVERSHOOT", "UNDERSHOOT", "OSCILLATES",
        "TOO_SLOW", "TOO_AGGRESSIVE", "LOOKS_GOOD", "EXIT"
    };

    // 7 buttons: 3 top row + 3 bottom row + EXIT small at bottom-right
    // Top row: OVERSHOOT, UNDERSHOOT, OSCILLATES
    // Bot row: TOO SLOW, TOO AGGRESSIVE, LOOKS GOOD
    // Far bottom-right: EXIT
    struct Button {
        int16_t x0, y0, x1, y1;
        uint32_t color;
        const char* label1;
        const char* label2;
    };
    Button buttons[NUM_BUTTONS] = {
        {  5, 150, 158, 190, 0xFF4444, "1. OVER-",      "   SHOOT"     },  // red
        {163, 150, 316, 190, 0x4488FF, "2. UNDER-",     "   SHOOT"     },  // blue
        {321, 150, 475, 190, 0xFF8800, "3. OSCIL-",     "   LATES"     },  // orange
        {  5, 195, 158, 235, 0xBB88FF, "4. TOO",        "   SLOW"      },  // purple
        {163, 195, 316, 235, 0xFF4488, "5. TOO",        "   AGGRO"     },  // pink
        {321, 195, 410, 235, 0x44CC44, "6. LOOKS",      "   GOOD!"     },  // green
        {415, 195, 475, 235, 0x888888, "EXIT",          ""             },  // gray
    };

    auto drawButtons = [&]() {
        for (int i = 0; i < NUM_BUTTONS; i++) {
            pros::screen::set_pen(buttons[i].color);
            pros::screen::fill_rect(buttons[i].x0, buttons[i].y0,
                                     buttons[i].x1, buttons[i].y1);
            pros::screen::set_pen(0xFFFFFF);
            int tx = buttons[i].x0 + 4;
            int ty = buttons[i].y0 + 4;
            pros::screen::print(TEXT_SMALL, tx, ty, "%s", buttons[i].label1);
            if (buttons[i].label2[0])
                pros::screen::print(TEXT_SMALL, tx, ty + 17, "%s", buttons[i].label2);
        }
    };

    auto detectButtonPress = [&]() -> int {
        pros::screen_touch_status_s_t touch = pros::screen::touch_status();
        if (touch.touch_status == pros::E_TOUCH_PRESSED) {
            for (int i = 0; i < NUM_BUTTONS; i++) {
                if (touch.x >= buttons[i].x0 && touch.x <= buttons[i].x1 &&
                    touch.y >= buttons[i].y0 && touch.y <= buttons[i].y1) {
                    return i;
                }
            }
        }
        return -1;
    };

    auto applyPID = [&]() {
        angular_controller.kP = workingKP;
        angular_controller.kD = workingKD;
    };

    // Helper: drain stale touch events — wait until screen is NOT being touched
    auto drainTouch = [&]() {
        // Wait for any active touch to end
        for (int i = 0; i < 40; i++) { // up to 2 seconds
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status != pros::E_TOUCH_PRESSED &&
                t.touch_status != pros::E_TOUCH_RELEASED) break;
            pros::delay(50);
        }
        pros::delay(200); // extra settle time
    };

    // Helper: wait for READY button tap (with 60s countdown, then indefinite)
    auto waitForReady = [&](int yPos, const char* message) {
        // Drain any stale touch from previous interaction
        drainTouch();
        pros::screen::set_pen(0x44CC44);
        pros::screen::fill_rect(340, 200, 475, 235);
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 370, 211, "READY");

        bool rdy = false;
        for (int sec = 60; sec > 0 && !rdy; sec--) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, yPos,
                "%s in %d s — tap READY     ", message, sec);
            controller.print(1, 0, "%s %ds", message, sec);
            for (int tick = 0; tick < 20 && !rdy; tick++) {
                pros::screen_touch_status_s_t t = pros::screen::touch_status();
                if (t.touch_status == pros::E_TOUCH_PRESSED &&
                    t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                    rdy = true;
                }
                pros::delay(50);
            }
        }
        if (!rdy) {
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_MEDIUM, 5, yPos,
                "Tap READY when repositioned!   ");
            controller.print(1, 0, "Tap READY!");
            while (!rdy) {
                pros::screen_touch_status_s_t t = pros::screen::touch_status();
                if (t.touch_status == pros::E_TOUCH_PRESSED &&
                    t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                    rdy = true;
                }
                pros::delay(50);
            }
        }
        pros::delay(300);
    };

    // Helper: run all 7 turn sub-tests sequentially with READY wait between each
    // Returns per-turn classification votes and aggregate error
    // classifications: 0=OVER 1=UNDER 2=OSCIL 3=SLOW 4=AGGRO 5=GOOD
    int turnVotes[7] = {}; // per-turn auto-classification for the latest round
    double roundPeakOvershoot = 0; // max overshoot across all turns in latest round
    int roundOvershootTurns = 0;   // how many turns had overshoot
    int roundTimeoutCount = 0;     // how many turns timed out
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

        logEvent("ROUND_START", round, workingKP, workingKD, 0, 0, 0, 0,
                 "Starting 7-turn test (sequential)");

        chassis.setPose(0, 0, 0);
        pros::delay(200);

        for (int s = 0; s < NUM_TURNS; s++) {
            // Show which sub-test is running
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

            // ─── ASYNC TURN WITH IMU TRAJECTORY SAMPLING ────────────
            float startHeading = chassis.getPose().theta;
            float targetHeading = targets[s];
            // Compute signed angular distance to detect crossings
            float angularDist = targetHeading - startHeading;
            if (angularDist > 180) angularDist -= 360;
            if (angularDist < -180) angularDist += 360;
            float direction = (angularDist >= 0) ? 1.0f : -1.0f; // +1 = CCW, -1 = CW

            // Sample buffer: heading every 20ms for up to 4500ms = max 225 samples
            constexpr int MAX_SAMPLES = 225;
            float headingSamples[MAX_SAMPLES];
            int numSamples = 0;
            int overshootCount = 0;  // how many times heading crossed past target
            float peakOvershoot = 0; // max degrees past target
            bool wasOverTarget = false;
            float peakVelocity = 0;  // deg/s

            uint32_t tBefore = pros::millis();
            chassis.turnToHeading(targets[s], 4000, {}, true); // async=true, 4s timeout

            // Sample at ~20ms intervals until move completes or timeout
            uint32_t sampleStart = pros::millis();
            while (pros::millis() - tBefore < 4500 && numSamples < MAX_SAMPLES) {
                float h = chassis.getPose().theta;
                headingSamples[numSamples] = h;

                // Compute signed error from target
                float errFromTarget = h - targetHeading;
                if (errFromTarget > 180) errFromTarget -= 360;
                if (errFromTarget < -180) errFromTarget += 360;

                // Detect overshoot: heading went past target in the turn direction
                bool overTarget = (direction > 0) ? (errFromTarget > 1.0f) : (errFromTarget < -1.0f);
                if (overTarget && !wasOverTarget) {
                    overshootCount++;
                    float mag = std::fabs(errFromTarget);
                    if (mag > peakOvershoot) peakOvershoot = mag;
                }
                wasOverTarget = overTarget;

                // Track peak angular velocity
                if (numSamples > 0) {
                    float dTheta = h - headingSamples[numSamples - 1];
                    if (dTheta > 180) dTheta -= 360;
                    if (dTheta < -180) dTheta += 360;
                    float vel = std::fabs(dTheta) / 0.020f; // deg/s
                    if (vel > peakVelocity) peakVelocity = vel;
                }

                numSamples++;
                pros::delay(20);
            }
            chassis.cancelMotion(); // ensure motion is stopped

            uint32_t tAfter = pros::millis();
            pros::delay(300); // brief settle
            lemlib::Pose p = chassis.getPose();
            double err = std::fabs(p.theta - targets[s]);
            if (err > 180) err = 360 - err;
            errors[s] = err;

            uint32_t elapsed = tAfter - tBefore;
            bool timedOut = elapsed >= 4000;

            // ─── AUTO-CLASSIFY THIS TURN ────────────────────────────
            // Classification based on trajectory + final error
            // Key insight: transient overshoot that corrects to small final error = GOOD
            // Only flag OVERSHOOT if final error is also bad, or peak is extreme
            int classification = 5; // default: LOOKS_GOOD
            const char* classLabel = "GOOD";

            if (overshootCount >= 2) {
                classification = 2; // OSCILLATES — multiple direction reversals
                classLabel = "OSCILLATES";
            } else if (overshootCount == 1 && err < 2.0 && peakOvershoot < 15.0) {
                // Transient overshoot that corrected — this is healthy PD behavior
                classification = 5; // LOOKS_GOOD
                classLabel = "GOOD (overshoot corrected)";
            } else if (overshootCount == 1 && (err >= 2.0 || peakOvershoot >= 15.0)) {
                // Overshoot that did NOT correct well, or extreme peak
                classification = 0; // OVERSHOOT
                classLabel = "OVERSHOOT";
            } else if (err > 5.0 && timedOut) {
                // Large error + timeout = undershoot / too slow
                if (peakVelocity < 100.0) {
                    classification = 3; // TOO_SLOW
                    classLabel = "TOO_SLOW";
                } else {
                    classification = 1; // UNDERSHOOT
                    classLabel = "UNDERSHOOT";
                }
            } else if (err > 2.0) {
                classification = 1; // UNDERSHOOT
                classLabel = "UNDERSHOOT";
            } else if (peakVelocity > 800.0 && err < 2.0) {
                classification = 4; // TOO_AGGRESSIVE (fast snap, but accurate)
                classLabel = "AGGRESSIVE";
            } else {
                classification = 5; // LOOKS_GOOD
                classLabel = "GOOD";
            }

            turnVotes[s] = classification;

            // Aggregate round-level overshoot data
            if (overshootCount > 0) {
                roundOvershootTurns++;
                if (peakOvershoot > roundPeakOvershoot) roundPeakOvershoot = peakOvershoot;
            }
            if (timedOut) roundTimeoutCount++;

            // Display result with classification
            pros::screen::set_pen(err < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 68,
                "  %.0f->%.1f  err:%.1f  ovr:%d  pk:%.0f  %s",
                targets[s], p.theta, err, overshootCount, peakOvershoot, classLabel);

            char detail[96];
            snprintf(detail, sizeof(detail), "%s settle=%lums overshoot=%d peak=%.1f peakVel=%.0f class=%s",
                     timedOut ? "TIMEOUT" : "SETTLED", (unsigned long)elapsed,
                     overshootCount, peakOvershoot, peakVelocity, classLabel);
            logEvent("TURN", round, workingKP, workingKD, s + 1,
                     targets[s], p.theta, err, detail);

            // Show sub-test result
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 88,
                "Turn %d/%d: err=%.1f  [%s]",
                s + 1, NUM_TURNS, err, classLabel);
            pros::screen::print(TEXT_SMALL, 5, 105,
                "Overshoot: %d crossings, peak %.1f deg, vel %.0f d/s",
                overshootCount, peakOvershoot, peakVelocity);

            // Between sub-tests: 10s pause to observe (tap to skip)
            if (s < NUM_TURNS - 1) {
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_SMALL, 5, 128,
                    "NEXT: %s", turnDescs[s + 1]);
                pros::screen::set_pen(0xAAAAAA);
                pros::screen::print(TEXT_SMALL, 5, 146,
                    "Hands OFF! Next turn in 10s (tap to skip)");
                controller.print(0, 0, "Next: %s", turnDescs[s + 1]);

                // 10 second countdown, tap anywhere to skip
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
                // Chassis heading carries over (turns are cumulative)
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

    // READY button — tap to start early, or wait for countdown
    drainTouch();
    pros::screen::set_pen(0x44CC44);
    pros::screen::fill_rect(340, 200, 475, 235);
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 370, 211, "READY");

    bool ready = false;
    for (int sec = 60; sec > 0 && !ready; sec--) {
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 160, "Starting in %d s — tap READY  ", sec);
        controller.print(1, 0, "Start in %ds", sec);
        for (int tick = 0; tick < 20 && !ready; tick++) {
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status == pros::E_TOUCH_PRESSED &&
                t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                ready = true;
            }
            pros::delay(50);
        }
    }
    if (!ready) {
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_MEDIUM, 5, 160, "Tap READY when robot is placed!   ");
        controller.print(1, 0, "Tap READY!");
        while (!ready) {
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status == pros::E_TOUCH_PRESSED &&
                t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                ready = true;
            }
            pros::delay(50);
        }
    }
    pros::delay(300); // debounce

    // ─── MAIN TUNING LOOP ───────────────────────────────────────────
    bool done = false;
    bool exited = false;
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
        roundTimeoutCount = 0;
        runTurnRound(round, roundAvgErr, roundMaxErr);

        // Store history
        avgErrHistory[round - 1] = roundAvgErr;
        maxErrHistory[round - 1] = roundMaxErr;
        kpHistory[round - 1] = workingKP;
        kdHistory[round - 1] = workingKD;

        // Show round summary and observation prompt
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

        // ─── AUTO-CLASSIFICATION: tally votes from 7 turns ──────────
        int voteCounts[6] = {}; // 0=OVER 1=UNDER 2=OSCIL 3=SLOW 4=AGGRO 5=GOOD
        for (int i = 0; i < 7; i++) voteCounts[turnVotes[i]]++;
        int autoChoice = 5; // default: LOOKS_GOOD
        int maxVotes = 0;
        // Priority: problems first (0-4), then GOOD (5)
        for (int i = 0; i < 6; i++) {
            if (voteCounts[i] > maxVotes) {
                maxVotes = voteCounts[i];
                autoChoice = i;
            }
        }
        // If GOOD ties with a problem, prefer GOOD only if 5+ turns say GOOD
        if (autoChoice != 5 && voteCounts[5] >= 5) autoChoice = 5;

        const char* autoLabel = choiceNames[autoChoice];
        char voteSummary[80];
        snprintf(voteSummary, sizeof(voteSummary),
                 "O:%d U:%d Osc:%d Sl:%d Ag:%d Good:%d",
                 voteCounts[0], voteCounts[1], voteCounts[2],
                 voteCounts[3], voteCounts[4], voteCounts[5]);
        logEvent("AUTO_CLASSIFY", round, workingKP, workingKD, autoChoice + 1,
                 0, 0, roundAvgErr, voteSummary);

        pros::screen::print(TEXT_SMALL, 5, 84,
            "IMU analysis: %s  (%s)", autoLabel, voteSummary);
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 100,
            "Auto-applying in 15s. Tap a button to override:");
        drawButtons();

        // Highlight the auto-selected button with a border
        pros::screen::set_pen(0xFFFF00);
        int ax0 = buttons[autoChoice].x0 - 2;
        int ay0 = buttons[autoChoice].y0 - 2;
        int ax1 = buttons[autoChoice].x1 + 2;
        int ay1 = buttons[autoChoice].y1 + 2;
        pros::screen::draw_rect(ax0, ay0, ax1, ay1);
        pros::screen::draw_rect(ax0 - 1, ay0 - 1, ax1 + 1, ay1 + 1);

        controller.print(0, 0, "R%d -> %s", round, autoLabel);
        controller.print(1, 0, "15s or tap override");

        // 15s countdown: auto-accept or user overrides by tapping a button
        drainTouch();
        int choice = -1;
        for (int sec = 15; sec > 0 && choice == -1; sec--) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 118,
                "Auto: %s in %d s...    ", autoLabel, sec);
            for (int tick = 0; tick < 20 && choice == -1; tick++) {
                choice = detectButtonPress();
                pros::delay(50);
            }
        }
        if (choice == -1) {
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
        double kpAdj = angKpStep(roundAvgErr);
        double kdAdj = angKdStep(roundAvgErr);

        char actionBuf[96];
        const char* actionMsg = actionBuf;
        switch (choice) {
            case 0: { // OVERSHOOT → increase kD proportional to error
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
            case 1: { // UNDERSHOOT → increase kP proportional to error
                workingKP += kpAdj;
                if (escalated) {
                    double kdRed = kdAdj * 0.5;
                    if (workingKD > kdRed) workingKD -= kdRed;
                    snprintf(actionBuf, sizeof(actionBuf),
                             "ESCALATED: kP +%.2f, kD -%.2f (err=%.1f deg, 3x under)",
                             kpAdj, kdRed, roundAvgErr);
                } else {
                    snprintf(actionBuf, sizeof(actionBuf),
                             "kP +%.2f (err=%.1f deg, reach target)",
                             kpAdj, roundAvgErr);
                }
                break;
            }
            case 2: { // OSCILLATES → decrease kP, increase kD (both proportional)
                double kpRed = kpAdj;
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                workingKD += kdAdj * 1.5;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP -%.2f, kD +%.2f (err=%.1f deg, stop oscillation)",
                         kpRed, kdAdj * 1.5, roundAvgErr);
                break;
            }
            case 3: { // TOO SLOW → increase kP, decrease kD (proportional)
                workingKP += kpAdj;
                double kdRed = kdAdj * 0.5;
                if (workingKD > kdRed) workingKD -= kdRed;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP +%.2f, kD -%.2f (err=%.1f deg, speed up)",
                         kpAdj, kdRed, roundAvgErr);
                break;
            }
            case 4: { // TOO AGGRESSIVE → decrease kP, increase kD (small proportional)
                double kpRed = kpAdj * 0.5;
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                workingKD += kdAdj * 0.5;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP -%.2f, kD +%.2f (err=%.1f deg, smoother)",
                         kpRed, kdAdj * 0.5, roundAvgErr);
                break;
            }
            case 5: // LOOKS GOOD → done, accept values
                done = true;
                actionMsg = "TUNING COMPLETE - values accepted";
                break;
            case 6: // EXIT → quit without accepting
                done = true;
                exited = true;
                workingKP = startKP;
                workingKD = startKD;
                actionMsg = "EXIT - original values restored";
                break;
        }

        // Clamp values
        if (workingKP < 0.5) workingKP = 0.5;
        if (workingKP > 20.0) workingKP = 20.0;
        if (workingKD < 0.0) workingKD = 0.0;
        if (workingKD > 80.0) workingKD = 80.0;

        // Log the action taken with before/after values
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

            // Plateau detection: error stable + same choice → near step-size limit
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

            // Diminishing returns: improvements shrinking each round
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

            // Error direction: monotonically improving or worsening?
            if (round >= 4) {
                bool allImproving = true, allWorsening = true;
                for (int r = 1; r < round; r++) {
                    if (avgErrHistory[r] >= avgErrHistory[r-1]) allImproving = false;
                    if (avgErrHistory[r] <= avgErrHistory[r-1]) allWorsening = false;
                }
                if (allImproving) {
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0,
                             "MONOTONIC_IMPROVE: Error has decreased every single round - great progress");
                } else if (allWorsening) {
                    logEvent("INSIGHT", round, workingKP, workingKD, 0, 0, 0, 0,
                             "MONOTONIC_WORSEN: Error has increased every round - something is fundamentally wrong");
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
                    "  Error trend: %.1f -> %.1f  %s",
                    prevAvg, currAvg, better ? "IMPROVING" : "WORSENING");
            }

            // Clear, bold repositioning instructions
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 90, ">>> BEFORE NEXT ROUND (7 turns with kP=%.2f kD=%.2f):",
                                workingKP, workingKD);
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 105,
                "  1. PICK UP the robot");
            pros::screen::print(TEXT_SMALL, 5, 118,
                "  2. Place it back on your TAPE MARK");
            pros::screen::print(TEXT_SMALL, 5, 131,
                "  3. Point it the SAME direction as before");
            pros::screen::print(TEXT_SMALL, 5, 144,
                "  4. Set it down gently, HANDS OFF");
            controller.print(0, 0, "kP%.2f kD%.2f", workingKP, workingKD);

            // READY button — tap when robot is repositioned
            drainTouch();
            pros::screen::set_pen(0x44CC44);
            pros::screen::fill_rect(340, 200, 475, 235);
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 370, 211, "READY");

            bool rdy = false;
            for (int sec = 60; sec > 0 && !rdy; sec--) {
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_MEDIUM, 5, 165,
                    "Next in %d s — tap READY     ", sec);
                controller.print(1, 0, "Next in %ds", sec);
                for (int tick = 0; tick < 20 && !rdy; tick++) {
                    pros::screen_touch_status_s_t t = pros::screen::touch_status();
                    if (t.touch_status == pros::E_TOUCH_PRESSED &&
                        t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                        rdy = true;
                    }
                    pros::delay(50);
                }
            }
            if (!rdy) {
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_MEDIUM, 5, 165,
                    "Tap READY when repositioned!   ");
                controller.print(1, 0, "Tap READY!");
                while (!rdy) {
                    pros::screen_touch_status_s_t t = pros::screen::touch_status();
                    if (t.touch_status == pros::E_TOUCH_PRESSED &&
                        t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                        rdy = true;
                    }
                    pros::delay(50);
                }
            }
            pros::delay(300); // debounce
        }
    }

    applyPID();

    // ─── SESSION SUMMARY LOG ────────────────────────────────────────
    char sessionSummary[128];
    snprintf(sessionSummary, sizeof(sessionSummary),
             "Rounds=%d | Start kP=%.2f kD=%.2f | Final kP=%.2f kD=%.2f | %s",
             totalRounds, startKP, startKD, workingKP, workingKD,
             exited ? "EXITED" : "COMPLETED");
    logEvent("SESSION_END", totalRounds, workingKP, workingKD, 0, startKP, startKD, 0,
             sessionSummary);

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
                     "Multiple TOO_SLOW reports. kD/kP ratio may be too high, consider lowering kD.");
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
                 "Round %d had lowest avg error %.2f deg with kP=%.2f kD=%.2f",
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

    // Exhausted warning: hit max rounds without acceptance
    if (totalRounds >= MAX_ROUNDS && !exited && choiceCounts[5] == 0) {
        logEvent("WARNING", totalRounds, workingKP, workingKD, 0, 0, 0, 0,
                 "EXHAUSTED: Hit max rounds without LOOKS_GOOD. May need different starting values or manual tuning.");
    }

    // Operator consistency warning: too many different choice types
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

    // kP/kD trajectory summary: net direction of tuning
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
    }

    pros::screen::set_pen(0xFFFF00);
    pros::screen::print(TEXT_SMALL, 5, 108,
        "kD/kP ratio: %.1f  %s", workingKD / workingKP,
        (workingKD / workingKP > 2.0 && workingKD / workingKP < 6.0) ? "(healthy)" : "(check log)");

    pros::screen::set_pen(0xFFFFFF);
    if (!exited) {
        pros::screen::print(TEXT_SMALL, 5, 130,
            "UPDATE drive.cpp angular_controller with these values!");
    }
    pros::screen::print(TEXT_SMALL, 5, 148, "Full log: /usd/angular_pid_tune.csv");
    pros::screen::print(TEXT_SMALL, 5, 166, "Values active in RAM until power cycle.");

    controller.print(0, 0, "%s kP%.2f kD%.2f", exited ? "EXIT" : "DONE", workingKP, workingKD);
    controller.print(1, 0, exited ? "Values restored" : "Update drive.cpp!");

    if (af) fclose(af);
}

// ═══════════════════════════════════════════════════════════════════════
// GUIDED LATERAL PID TUNING
// ═══════════════════════════════════════════════════════════════════════
//
// PURPOSE:
//   Walks the operator through a structured lateral (driving distance)
//   PID tuning process with brain screen instructions, 60-second prep
//   breaks, and live error measurements.
//
// MANUAL OVERVIEW:
//   1. Place robot on flat field with at least 48" of clear straight
//      space in front.  Mark the start position with tape.
//   2. Run this function from autonomous().
//   3. Between each round, measure where the robot actually stopped
//      vs. where it was supposed to stop.
//   4. Adjust kP / kD in drive.cpp, re-upload, and re-run.
//
// TUNING STEPS (displayed on brain):
//   Round 1 — 24" forward: Basic distance check.
//   Round 2 — 24" forward + 24" reverse: Tests symmetry.
//   Round 3 — 12" forward (short): Small distance accuracy.
//   Round 4 — 48" forward (long): Large distance accuracy.
//   Round 5 — Repeated 24" forward×3: Consistency over repetitions.
// ═══════════════════════════════════════════════════════════════════════

void guidedLateralPIDTuning() {
    // --- Open log file ---
    FILE* lf = fopen("/usd/lateral_pid_tune.csv", "w");
    if (lf) {
        fprintf(lf, "timestamp_ms,event_type,round,kP,kD,step,target_in,actual_in,error_in,detail\n");
    }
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

    // Working copies of PID values
    double workingKP = lateral_controller.kP;
    double workingKD = lateral_controller.kD;
    double startKP = workingKP;
    double startKD = workingKD;

    logEvent("SESSION_START", 0, workingKP, workingKD, 0, 0, 0, 0,
             "Interactive lateral PID tuning session started");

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

    // 7 buttons: 3 top row + 3 bottom row + EXIT small at bottom-right
    struct Button {
        int16_t x0, y0, x1, y1;
        uint32_t color;
        const char* label1;
        const char* label2;
    };
    Button buttons[NUM_BUTTONS] = {
        {  5, 150, 158, 190, 0xFF4444, "1. OVER-",      "   SHOOT"     },
        {163, 150, 316, 190, 0x4488FF, "2. UNDER-",     "   SHOOT"     },
        {321, 150, 475, 190, 0xFF8800, "3. OSCIL-",     "   LATES"     },
        {  5, 195, 158, 235, 0xBB88FF, "4. TOO",        "   SLOW"      },
        {163, 195, 316, 235, 0xFF4488, "5. TOO",        "   AGGRO"     },
        {321, 195, 410, 235, 0x44CC44, "6. LOOKS",      "   GOOD!"     },
        {415, 195, 475, 235, 0x888888, "EXIT",          ""             },
    };

    auto drawButtons = [&]() {
        for (int i = 0; i < NUM_BUTTONS; i++) {
            pros::screen::set_pen(buttons[i].color);
            pros::screen::fill_rect(buttons[i].x0, buttons[i].y0,
                                     buttons[i].x1, buttons[i].y1);
            pros::screen::set_pen(0xFFFFFF);
            int tx = buttons[i].x0 + 4;
            int ty = buttons[i].y0 + 4;
            pros::screen::print(TEXT_SMALL, tx, ty, "%s", buttons[i].label1);
            if (buttons[i].label2[0])
                pros::screen::print(TEXT_SMALL, tx, ty + 17, "%s", buttons[i].label2);
        }
    };

    auto detectButtonPress = [&]() -> int {
        pros::screen_touch_status_s_t touch = pros::screen::touch_status();
        if (touch.touch_status == pros::E_TOUCH_PRESSED) {
            for (int i = 0; i < NUM_BUTTONS; i++) {
                if (touch.x >= buttons[i].x0 && touch.x <= buttons[i].x1 &&
                    touch.y >= buttons[i].y0 && touch.y <= buttons[i].y1) {
                    return i;
                }
            }
        }
        return -1;
    };

    auto applyPID = [&]() {
        lateral_controller.kP = workingKP;
        lateral_controller.kD = workingKD;
    };

    // Helper: drain stale touch events — wait until screen is NOT being touched
    auto drainTouch = [&]() {
        // Wait for any active touch to end
        for (int i = 0; i < 40; i++) { // up to 2 seconds
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status != pros::E_TOUCH_PRESSED &&
                t.touch_status != pros::E_TOUCH_RELEASED) break;
            pros::delay(50);
        }
        pros::delay(200); // extra settle time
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
        {48, false, "48in long"},
        {72, false, "72in fwd"},
        {72, true,  "72in fwd+rev"},
        {24, false, "24in fwd (repeat)"},
    };
    constexpr int NUM_TESTS = 8;

    // Helper: wait for READY button tap (with 60s countdown, then indefinite)
    auto waitForReady = [&](int yPos, const char* message) {
        // Drain any stale touch from previous interaction
        drainTouch();
        pros::screen::set_pen(0x44CC44);
        pros::screen::fill_rect(340, 200, 475, 235);
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 370, 211, "READY");

        bool rdy = false;
        for (int sec = 60; sec > 0 && !rdy; sec--) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, yPos,
                "%s in %d s — tap READY     ", message, sec);
            controller.print(1, 0, "%s %ds", message, sec);
            for (int tick = 0; tick < 20 && !rdy; tick++) {
                pros::screen_touch_status_s_t t = pros::screen::touch_status();
                if (t.touch_status == pros::E_TOUCH_PRESSED &&
                    t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                    rdy = true;
                }
                pros::delay(50);
            }
        }
        if (!rdy) {
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_MEDIUM, 5, yPos,
                "Tap READY when repositioned!   ");
            controller.print(1, 0, "Tap READY!");
            while (!rdy) {
                pros::screen_touch_status_s_t t = pros::screen::touch_status();
                if (t.touch_status == pros::E_TOUCH_PRESSED &&
                    t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                    rdy = true;
                }
                pros::delay(50);
            }
        }
        pros::delay(300);
    };

    // Helper: run ALL 8 drive tests in one round, return avg/max error
    int testVotes[8] = {}; // per-test classification: 0=OVER 1=UNDER 2=OSCIL 3=SLOW 4=AGGRO 5=GOOD
    int roundOscillationTests = 0;  // how many tests showed oscillation this round
    double roundPeakOvershoot = 0;  // max overshoot past target across all tests
    int roundOvershootTests = 0;    // how many tests had any overshoot
    int roundTimeoutTests = 0;      // how many tests timed out
    auto runDriveRound = [&](int round, double& outAvgErr, double& outMaxErr) {
        double totalErr = 0, maxErr = 0;
        double totalDrift = 0, maxDrift = 0;
        int errCount = 0;
        roundOscillationTests = 0;
        roundPeakOvershoot = 0;
        roundOvershootTests = 0;
        roundTimeoutTests = 0;
        for (int i = 0; i < NUM_TESTS; i++) testVotes[i] = 5; // default GOOD

        logEvent("ROUND_START", round, workingKP, workingKD, 0, 0, 0, 0,
                 "Running all 8 drive tests");

        for (int t = 0; t < NUM_TESTS; t++) {
            DriveTest& test = tests[t];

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
            controller.print(0, 0, "R%d T%d/%d", round, t + 1, NUM_TESTS);
            controller.print(1, 0, "%s", test.desc);

            chassis.setPose(0, 0, 0);
            pros::delay(200);

            logEvent("TEST_START", round, workingKP, workingKD, t + 1,
                     test.distance, 0, 0, test.desc);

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

            uint32_t tBefore = pros::millis();
            chassis.moveToPoint(0, test.distance, timeout, fwdParams, true); // async=true

            // Poll position at ~20ms intervals until motion completes or timeout+500ms
            while (pros::millis() - tBefore < (uint32_t)(timeout + 500) && numPosSamples < MAX_POS_SAMPLES) {
                lemlib::Pose sp = chassis.getPose();
                float y = sp.y;
                ySamples[numPosSamples] = y;

                // Check if Y is past the target (overshoot)
                bool overTarget = (y > test.distance + 0.3f); // 0.3" dead band
                if (overTarget && !wasOverTarget) {
                    overshootCount++;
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

            uint32_t tAfter = pros::millis();
            pros::delay(300); // brief settle
            lemlib::Pose p = chassis.getPose();
            double fwdErr = std::fabs(p.y - test.distance);
            double lateralDrift = std::fabs(p.x);
            uint32_t fwdTime = tAfter - tBefore;
            bool fwdTimeout = fwdTime >= (uint32_t)timeout;

            // Detect direction reversals in trajectory (sign changes in dy)
            // This catches oscillation even if the robot doesn't cross the target
            int directionReversals = 0;
            if (numPosSamples > 4) {
                // Smooth: compare in windows of 3 to avoid noise
                int lastDir = 0; // +1=forward, -1=backward
                for (int k = 2; k < numPosSamples; k++) {
                    float dy = ySamples[k] - ySamples[k - 2];
                    int curDir = (dy > 0.1f) ? 1 : (dy < -0.1f) ? -1 : 0;
                    if (curDir != 0 && lastDir != 0 && curDir != lastDir) {
                        directionReversals++;
                    }
                    if (curDir != 0) lastDir = curDir;
                }
            }

            pros::screen::set_pen(fwdErr < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 68,
                "  Fwd %.0f\" -> (%.1f, %.1f)  err:%.1f\"  drift:%.1f\"  %lums %s",
                test.distance, p.x, p.y, fwdErr, lateralDrift,
                (unsigned long)fwdTime, fwdErr < 1.0 ? "OK" : "HIGH");

            // Show oscillation data on screen if detected
            if (overshootCount >= 2 || directionReversals >= 3) {
                pros::screen::set_pen(0xFF8800);
                pros::screen::print(TEXT_SMALL, 5, 84,
                    "  OSCILLATION: %d overshoots, %d reversals, peak %.1f\"",
                    overshootCount, directionReversals, peakOvershoot);
            }

            char fwdDetail[128];
            snprintf(fwdDetail, sizeof(fwdDetail),
                     "%s settle=%lums drift=%.2f oscOvers=%d dirRevs=%d peakOver=%.2f spd=%.0f samples=%d",
                     fwdTimeout ? "TIMEOUT" : "SETTLED", (unsigned long)fwdTime, lateralDrift,
                     overshootCount, directionReversals, peakOvershoot, peakSpeed, numPosSamples);
            logEvent("MOVE_FWD", round, workingKP, workingKD, t + 1,
                     test.distance, p.y, fwdErr, fwdDetail);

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
                chassis.moveToPoint(0, 0, revTimeout, revParams, false);
                uint32_t rAfter = pros::millis();
                pros::delay(1000); // extra settle time
                lemlib::Pose p2 = chassis.getPose();
                double returnErr = std::sqrt(p2.x * p2.x + p2.y * p2.y);
                uint32_t revTime = rAfter - rBefore;
                bool revTimedOut = revTime >= (uint32_t)revTimeout;

                pros::screen::set_pen(returnErr < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
                pros::screen::print(TEXT_SMALL, 5, 84,
                    "  Rev -> (%.1f, %.1f)  return_err:%.1f\"  %lums",
                    p2.x, p2.y, returnErr, (unsigned long)revTime);

                char revDetail[80];
                snprintf(revDetail, sizeof(revDetail), "%s settle=%lums return_err=%.2f",
                         revTimedOut ? "TIMEOUT" : "SETTLED", (unsigned long)revTime, returnErr);
                logEvent("MOVE_REV", round, workingKP, workingKD, t + 1,
                         0, p2.y, returnErr, revDetail);

                totalErr += returnErr;
                errCount++;
                if (returnErr > maxErr) maxErr = returnErr;
            }

            // ─── PER-TEST AUTO-CLASSIFICATION (position + trajectory data) ─────
            // Now uses trajectory sampling: overshootCount, directionReversals, peakOvershoot
            double pctErr = (test.distance > 0) ? (fwdErr / test.distance * 100.0) : 0;
            bool wentPast = (p.y > test.distance + 0.5); // final position past target >0.5"
            bool stoppedShort = (p.y < test.distance - 0.5); // final position short >0.5"

            int vote = 5; // default GOOD
            if (overshootCount >= 2 || directionReversals >= 4) {
                // OSCILLATES — robot crossed target 2+ times, or had 4+ direction changes
                vote = 2;
            } else if (directionReversals >= 3 && fwdErr > 1.0) {
                // Borderline oscillation with significant final error
                vote = 2;
            } else if (fwdErr < 1.0 && lateralDrift < 1.5 && overshootCount <= 1) {
                if (overshootCount == 1 && peakOvershoot < 2.0) {
                    vote = 5; // GOOD — transient overshoot that self-corrected
                } else if (overshootCount == 0) {
                    vote = 5; // GOOD — clean approach
                } else {
                    vote = 0; // overshoot >2" peak even though final err is small
                }
            } else if (overshootCount == 1 && (fwdErr >= 2.0 || peakOvershoot >= 3.0)) {
                vote = 0; // OVERSHOOT that did NOT self-correct, or extreme peak
            } else if (wentPast && fwdErr > 1.0) {
                vote = 0; // OVERSHOOT — final position past target
            } else if (stoppedShort && fwdErr > 3.0 && fwdTimeout) {
                if (peakSpeed < 15.0) {
                    vote = 3; // TOO_SLOW — barely moved + timed out
                } else {
                    vote = 1; // UNDERSHOOT with timeout
                }
            } else if (stoppedShort && fwdErr > 1.0) {
                vote = 1; // UNDERSHOOT
            } else if (lateralDrift > 2.5) {
                vote = 4; // TOO_AGGRESSIVE — high lateral drift
            } else if (peakSpeed > 80.0 && fwdErr < 1.5) {
                vote = 4; // TOO_AGGRESSIVE — very fast snap but accuracy OK
            } else if (fwdErr > 1.0) {
                vote = 1; // generic UNDERSHOOT
            }
            testVotes[t] = vote;

            // Aggregate round-level trajectory data
            if (overshootCount > 0) {
                roundOvershootTests++;
                if (peakOvershoot > roundPeakOvershoot) roundPeakOvershoot = peakOvershoot;
            }
            if (overshootCount >= 2 || directionReversals >= 3) roundOscillationTests++;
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

            // Between sub-tests: reposition with READY button (skip after last test)
            if (t < NUM_TESTS - 1) {
                DriveTest& nextTest = tests[t + 1];
                pros::screen::set_pen(0x44CC44);
                pros::screen::print(TEXT_MEDIUM, 5, 115,
                    "=== PICK UP ROBOT & RESET ===");
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 138,
                    "1. Pick up  2. Tape mark  3. Point STRAIGHT  4. Set down");
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_SMALL, 5, 155,
                    "NEXT TEST: %s  (kP=%.2f kD=%.2f)",
                    nextTest.desc, workingKP, workingKD);
                controller.print(0, 0, "Next: %s", nextTest.desc);
                waitForReady(178, "Next test");
            }
        }

        // Aggregate results across all tests
        outAvgErr = (errCount > 0) ? totalErr / errCount : 0;
        outMaxErr = maxErr;
        lastRoundDrift = totalDrift / NUM_TESTS;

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
    pros::screen::print(TEXT_SMALL, 5, 136, "  Hands OFF while driving! Don't touch the robot.");
    controller.print(0, 0, "Lateral PID Tune");

    // READY button — tap to start early, or wait for countdown
    drainTouch();
    pros::screen::set_pen(0x44CC44);
    pros::screen::fill_rect(340, 200, 475, 235);
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 370, 211, "READY");

    bool ready = false;
    for (int sec = 60; sec > 0 && !ready; sec--) {
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 160, "Starting in %d s — tap READY  ", sec);
        controller.print(1, 0, "Start in %ds", sec);
        for (int tick = 0; tick < 20 && !ready; tick++) {
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status == pros::E_TOUCH_PRESSED &&
                t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                ready = true;
            }
            pros::delay(50);
        }
    }
    if (!ready) {
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_MEDIUM, 5, 160, "Tap READY when robot is placed!   ");
        controller.print(1, 0, "Tap READY!");
        while (!ready) {
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status == pros::E_TOUCH_PRESSED &&
                t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                ready = true;
            }
            pros::delay(50);
        }
    }
    pros::delay(300); // debounce

    // ─── MAIN TUNING LOOP ───────────────────────────────────────────
    bool done = false;
    bool exited = false;
    for (int round = 1; round <= MAX_ROUNDS && !done; round++) {
        applyPID();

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

        // Store history
        avgErrHistory[round - 1] = roundAvgErr;
        maxErrHistory[round - 1] = roundMaxErr;
        driftHistory[round - 1] = lastRoundDrift;
        kpHistory[round - 1] = workingKP;
        kdHistory[round - 1] = workingKD;

        // Show round summary and observation prompt
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5,
            "Round %d COMPLETE   kP=%.2f  kD=%.2f", round, workingKP, workingKD);
        pros::screen::print(TEXT_SMALL, 5, 30,
            "All %d tests done. Avg err: %.1f\"  Max err: %.1f\"  Drift: %.1f\"",
            NUM_TESTS, roundAvgErr, roundMaxErr, lastRoundDrift);
        pros::screen::set_pen(roundMaxErr < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, 48,
            "Overall: %s", roundMaxErr < 1.0 ? "PASS — stopping well" : "NEEDS TUNING");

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

        // ─── AUTO-CLASSIFICATION: tally votes from 8 drive tests ────
        int voteCounts[6] = {}; // 0=OVER 1=UNDER 2=OSCIL 3=SLOW 4=AGGRO 5=GOOD
        for (int i = 0; i < NUM_TESTS; i++) voteCounts[testVotes[i]]++;
        int autoChoice = 5; // default: LOOKS_GOOD
        int maxVotes = 0;
        // Priority: problems first (0-4), then GOOD (5)
        for (int i = 0; i < 6; i++) {
            if (voteCounts[i] > maxVotes) {
                maxVotes = voteCounts[i];
                autoChoice = i;
            }
        }
        // If GOOD ties with a problem, prefer GOOD only if 6+ tests say GOOD
        if (autoChoice != 5 && voteCounts[5] >= 6) autoChoice = 5;

        const char* autoLabel = choiceNames[autoChoice];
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
            "Auto-applying in 15s. Tap a button to override:");
        drawButtons();

        // Highlight the auto-selected button with a border
        pros::screen::set_pen(0xFFFF00);
        int ax0 = buttons[autoChoice].x0 - 2;
        int ay0 = buttons[autoChoice].y0 - 2;
        int ax1 = buttons[autoChoice].x1 + 2;
        int ay1 = buttons[autoChoice].y1 + 2;
        pros::screen::draw_rect(ax0, ay0, ax1, ay1);
        pros::screen::draw_rect(ax0 - 1, ay0 - 1, ax1 + 1, ay1 + 1);

        controller.print(0, 0, "R%d -> %s", round, autoLabel);
        controller.print(1, 0, "15s or tap override");

        // 15s countdown: auto-accept or user overrides by tapping a button
        drainTouch();
        int choice = -1;
        for (int sec = 15; sec > 0 && choice == -1; sec--) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 118,
                "Auto: %s in %d s...    ", autoLabel, sec);
            for (int tick = 0; tick < 20 && choice == -1; tick++) {
                choice = detectButtonPress();
                pros::delay(50);
            }
        }
        if (choice == -1) {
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

        char actionBuf[96];
        const char* actionMsg = actionBuf;
        switch (choice) {
            case 0: { // OVERSHOOT → increase kD proportional to error
                workingKD += kdAdj;
                if (escalated) {
                    double kpRed = kpAdj * 0.5;
                    workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                    snprintf(actionBuf, sizeof(actionBuf),
                             "ESCALATED: kP -%.2f, kD +%.2f (err=%.2fin, 3x over)",
                             kpRed, kdAdj, roundAvgErr);
                } else {
                    snprintf(actionBuf, sizeof(actionBuf),
                             "kD +%.2f (err=%.2fin, dampen overshoot)",
                             kdAdj, roundAvgErr);
                }
                break;
            }
            case 1: { // UNDERSHOOT → increase kP proportional to error
                workingKP += kpAdj;
                if (escalated) {
                    double kdRed = kdAdj * 0.5;
                    if (workingKD > kdRed) workingKD -= kdRed;
                    snprintf(actionBuf, sizeof(actionBuf),
                             "ESCALATED: kP +%.2f, kD -%.2f (err=%.2fin, 3x under)",
                             kpAdj, kdRed, roundAvgErr);
                } else {
                    snprintf(actionBuf, sizeof(actionBuf),
                             "kP +%.2f (err=%.2fin, reach target)",
                             kpAdj, roundAvgErr);
                }
                break;
            }
            case 2: { // OSCILLATES → decrease kP, increase kD (both proportional)
                double kpRed = kpAdj;
                workingKP = (workingKP > kpRed) ? workingKP - kpRed : workingKP;
                workingKD += kdAdj * 1.5;
                snprintf(actionBuf, sizeof(actionBuf),
                         "kP -%.2f, kD +%.2f (err=%.2fin, stop oscillation)",
                         kpRed, kdAdj * 1.5, roundAvgErr);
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
            case 5: // LOOKS GOOD → done
                done = true;
                actionMsg = "TUNING COMPLETE - values accepted";
                break;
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

            // READY button — tap when robot is repositioned
            drainTouch();
            pros::screen::set_pen(0x44CC44);
            pros::screen::fill_rect(340, 200, 475, 235);
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 370, 211, "READY");

            bool rdy = false;
            for (int sec = 60; sec > 0 && !rdy; sec--) {
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_MEDIUM, 5, 165,
                    "Next in %d s — tap READY     ", sec);
                controller.print(1, 0, "Next in %ds", sec);
                for (int tick = 0; tick < 20 && !rdy; tick++) {
                    pros::screen_touch_status_s_t t = pros::screen::touch_status();
                    if (t.touch_status == pros::E_TOUCH_PRESSED &&
                        t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                        rdy = true;
                    }
                    pros::delay(50);
                }
            }
            if (!rdy) {
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_MEDIUM, 5, 165,
                    "Tap READY when repositioned!   ");
                controller.print(1, 0, "Tap READY!");
                while (!rdy) {
                    pros::screen_touch_status_s_t t = pros::screen::touch_status();
                    if (t.touch_status == pros::E_TOUCH_PRESSED &&
                        t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                        rdy = true;
                    }
                    pros::delay(50);
                }
            }
            pros::delay(300); // debounce
        }
    }

    applyPID();

    // ─── SESSION SUMMARY LOG ────────────────────────────────────────
    char sessionSummary[128];
    snprintf(sessionSummary, sizeof(sessionSummary),
             "Rounds=%d | Start kP=%.2f kD=%.2f | Final kP=%.2f kD=%.2f | %s",
             totalRounds, startKP, startKD, workingKP, workingKD,
             exited ? "EXITED" : "COMPLETED");
    logEvent("SESSION_END", totalRounds, workingKP, workingKD, 0, startKP, startKD, 0,
             sessionSummary);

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

    if (totalRounds >= 2) {
        double firstErr = avgErrHistory[0];
        double lastErr = avgErrHistory[totalRounds - 1];
        bool improved = lastErr < firstErr;
        pros::screen::set_pen(improved ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, 88,
            "Error: %.2f\" -> %.2f\" (%s %.0f%%)",
            firstErr, lastErr,
            improved ? "IMPROVED" : "WORSENED",
            std::fabs(1.0 - lastErr / firstErr) * 100);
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
    pros::screen::print(TEXT_SMALL, 5, 148, "Full log: /usd/lateral_pid_tune.csv");
    pros::screen::print(TEXT_SMALL, 5, 166, "Values active in RAM until power cycle.");

    controller.print(0, 0, "%s kP%.2f kD%.2f", exited ? "EXIT" : "DONE", workingKP, workingKD);
    controller.print(1, 0, exited ? "Values restored" : "Update drive.cpp!");

    if (lf) fclose(lf);
}

void parking(){
    chassis.setPose(0, 0, 0);
    matchLoader.toggle();
    chassis.moveToPoint(0, 10, 2000);
    chassis.turnToHeading(-47, 1000);
    chassis.moveToPoint(-20, 26.5, 2000);
    chassis.turnToHeading(-75, 1000);
    chassis.moveToPoint(-22, 30, 2000);
    hood.toggle();
    //chassis.turnToHeading(90, 1000);
    chassis.moveToPoint(-34, 30, 1500,{.minSpeed=100});
}



// ═══════════════════════════════════════════════════════════════════════
// IMU PLACEMENT VALIDATION
// ═══════════════════════════════════════════════════════════════════════
//
// PURPOSE:
//   Runs a series of automated tests to validate that the IMU (port 17)
//   is mounted correctly.  Results are printed to the V5 brain screen
//   AND logged to /usd/imu_validation.csv on the SD card.
//
// MANUAL STEPS BEFORE RUNNING:
//   1. Place the robot on a FLAT, LEVEL surface (tile field is ideal).
//   2. Make sure the robot is POWERED ON and the IMU has completed its
//      initial calibration (LED on the sensor stops blinking).
//   3. Mark the robot's starting position on the field with tape so you
//      can visually verify 360° return accuracy.
//   4. Ensure the SD card is inserted (for CSV logging).
//   5. Keep your hands OFF the robot for the entire test — vibrations
//      from touching it will corrupt the drift readings.
//   6. Run this function from autonomous() (it blocks for ~35 seconds).
//
// WHAT EACH TEST DOES:
//   Test 1 — Static Drift (10 s):  Robot sits still.  Measures how much
//            the heading drifts due to sensor noise / EMI / vibration.
//            PASS: drift < 0.5°.
//
//   Test 2 — Motor Vibration (5 s):  All 6 drive motors spin at full
//            speed with wheels ON THE GROUND (robot should not move if
//            you hold it or block wheels).  Measures heading change
//            caused by motor EMI / frame vibration.
//            PASS: drift < 1.0°.
//            *** MANUAL: Hold the robot firmly so it doesn't drive away,
//            ***         OR lift the robot so wheels are off the ground.
//
//   Test 3 — 360° Rotation:  LemLib turns the robot through 4 × 90°
//            headings (90 → 180 → 270 → 0).  Checks that the final
//            heading is within ±2° of 0°.
//            PASS: |final heading| < 2.0°.
//
//   Test 4 — Heading Consistency (3 rapid 360° spins):  Repeats the
//            4 × 90° turn sequence 3 times.  Checks accumulated error.
//            PASS: accumulated error < 3.0° after 3 full rotations.
//
// AFTER THE TEST:
//   - Read PASS/FAIL for each test on the brain screen.
//   - Pull the SD card and open /usd/imu_validation.csv for full data.
//   - If any test FAILS, consider relocating the IMU:
//       • Away from drive motors (reduce EMI)
//       • On a rigid mount (reduce vibration)
//       • As level as possible (reduce gravity cross-axis coupling)
// ═══════════════════════════════════════════════════════════════════════

void validateIMU() {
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
    bool testPassed[4] = {false, false, false, false};
    int  testRunCount[4] = {0, 0, 0, 0};
    double testValues[4] = {0, 0, 0, 0};    // primary metric per test
    double testMaxDev[4] = {0, 0, 0, 0};    // secondary metric
    const char* testNames[4] = {"Static Drift", "Motor Vibration", "360 Rotation", "3x Consistency"};
    // Variables that persist across re-runs
    double staticDrift = 0, motorDrift = 0, err360 = 0, totalAccumulated = 0;
    double maxDeviation = 0;
    double h90 = 0, h180 = 0, h270 = 0, h360 = 0;
    double err90 = 0, err180 = 0, err270 = 0;
    double rotationErrors[3] = {0, 0, 0};

    // ─── TOUCHSCREEN BUTTON HELPERS ─────────────────────────────────
    struct Btn {
        int16_t x0, y0, x1, y1;
        uint32_t color;
        const char* label;
    };

    auto drawBtn = [](const Btn& b) {
        pros::screen::set_pen(b.color);
        pros::screen::fill_rect(b.x0, b.y0, b.x1, b.y1);
        pros::screen::set_pen(0xFFFFFF);
        int tx = b.x0 + (b.x1 - b.x0) / 2 - 30;
        int ty = b.y0 + (b.y1 - b.y0) / 2 - 6;
        pros::screen::print(TEXT_SMALL, tx, ty, "%s", b.label);
    };

    auto btnHit = [](const Btn& b) -> bool {
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        if (t.touch_status == pros::E_TOUCH_PRESSED) {
            return (t.x >= b.x0 && t.x <= b.x1 && t.y >= b.y0 && t.y <= b.y1);
        }
        return false;
    };

    // Common buttons
    Btn btnReady   = {170, 200, 310, 235, 0x44CC44, "READY"};
    Btn btnRerun   = { 20, 200, 160, 235, 0xFF8800, "RE-RUN"};
    Btn btnNext    = {320, 200, 460, 235, 0x4488FF, "NEXT"};
    Btn btnSkip    = {170, 200, 310, 235, 0x888888, "SKIP"};

    // Draw a horizontal progress bar at y position
    auto drawProgressBar = [](int x, int y, int w, int h, int pct, uint32_t fg, uint32_t bg) {
        pros::screen::set_pen(bg);
        pros::screen::fill_rect(x, y, x + w, y + h);
        int filled = (w * pct) / 100;
        pros::screen::set_pen(fg);
        pros::screen::fill_rect(x, y, x + filled, y + h);
    };

    // Wait for READY button or countdown to zero; returns true if operator tapped READY
    auto waitReadyOrCountdown = [&](int seconds, const char* ctrlMsg) -> bool {
        for (int sec = seconds; sec > 0; sec--) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 175,
                "  Auto-start in %d s — or tap READY now  ", sec);
            drawProgressBar(5, 192, 155, 6, ((seconds - sec) * 100) / seconds, 0x44CC44, 0x333333);
            drawBtn(btnReady);
            controller.print(1, 0, "%s %ds", ctrlMsg, sec);

            // Check for touch every 50ms within each second
            for (int tick = 0; tick < 20; tick++) {
                if (btnHit(btnReady)) {
                    pros::delay(300);
                    logEvent("OPERATOR", "Countdown", "ready_tap", (double)(seconds - sec),
                             true, 0, "Operator tapped READY early");
                    return true;
                }
                pros::delay(50);
            }
        }
        return false;
    };

    // After a test: show result, draw RE-RUN / NEXT buttons, return true if re-run requested
    auto showTestResult = [&](int testIdx, bool pass, const char* headline,
                              const char* line1, const char* line2) -> bool {
        pros::screen::erase();
        pros::screen::set_pen(pass ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "Test %d: %s — %s",
                            testIdx + 1, testNames[testIdx], pass ? "PASS" : "FAIL");
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 5, 30, "%s", headline);
        pros::screen::print(TEXT_SMALL, 5, 50, "%s", line1);
        if (line2[0]) pros::screen::print(TEXT_SMALL, 5, 68, "%s", line2);

        // Show run count
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 90, "  (Run #%d for this test)", testRunCount[testIdx]);

        // Explain what the result means
        pros::screen::set_pen(0xFFFF00);
        if (!pass) {
            const char* hints[4] = {
                "TIP: Ensure robot is perfectly still on level surface. Check for air currents.",
                "TIP: Move IMU further from motors. Check wiring for EMI shielding.",
                "TIP: Check IMU is rigidly mounted. Loose screws cause rotation error.",
                "TIP: Growing error = systematic drift. May need IMU relocation or replacement."
            };
            pros::screen::print(TEXT_SMALL, 5, 112, "%s", hints[testIdx]);
        } else {
            pros::screen::print(TEXT_SMALL, 5, 112, "Good result! IMU performing well on this metric.");
        }

        // Draw buttons — show SKIP after first re-run attempt
        bool showSkip = (testRunCount[testIdx] >= 2);
        pros::screen::set_pen(0xFFFFFF);
        if (showSkip) {
            pros::screen::print(TEXT_SMALL, 5, 140, "RE-RUN to retry | NEXT to accept | SKIP to move on");
        } else {
            pros::screen::print(TEXT_SMALL, 5, 140, "Tap RE-RUN to retry, or NEXT to continue.");
        }
        drawBtn(btnRerun);
        drawBtn(btnNext);
        if (showSkip) drawBtn(btnSkip);

        controller.print(0, 0, "T%d:%s %s", testIdx + 1, pass ? "PASS" : "FAIL", testNames[testIdx]);
        controller.print(1, 0, showSkip ? "RERUN/NEXT/SKIP" : "RE-RUN or NEXT?");

        // Wait for button tap
        while (true) {
            if (btnHit(btnRerun)) {
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "rerun_requested",
                         (double)testRunCount[testIdx], true, 0,
                         "Operator chose to re-run test");
                return true;
            }
            if (btnHit(btnNext)) {
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "accepted_result",
                         (double)testRunCount[testIdx], pass, 0,
                         pass ? "Result accepted" : "Failed result accepted, moving on");
                return false;
            }
            if (showSkip && btnHit(btnSkip)) {
                pros::delay(300);
                logEvent("OPERATOR", testNames[testIdx], "skipped",
                         (double)testRunCount[testIdx], false, 0,
                         "Operator skipped test after multiple re-runs");
                return false;
            }
            pros::delay(50);
        }
    };

    logEvent("SESSION", "ALL", "session_start", 0, true, 0,
             "Interactive IMU validation session started");

    // ─── WELCOME SCREEN ─────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== IMU VALIDATION SUITE ===");
    pros::screen::print(TEXT_SMALL, 5, 28, "4 automated tests with operator interaction");
    pros::screen::print(TEXT_SMALL, 5, 48, "OVERVIEW:");
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_SMALL, 5, 65, "  T1: Static Drift     — robot still for 10s");
    pros::screen::print(TEXT_SMALL, 5, 80, "  T2: Motor Vibration   — motors at 100%%, 5s");
    pros::screen::print(TEXT_SMALL, 5, 95, "  T3: 360 Rotation      — 4x 90 degree turns");
    pros::screen::print(TEXT_SMALL, 5, 110, "  T4: 3x Consistency    — 3 full spins");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 133, "After each test you can RE-RUN or continue.");
    pros::screen::print(TEXT_SMALL, 5, 148, "Tap READY when robot is placed and you are set.");
    controller.print(0, 0, "IMU Validation");

    // Ensure IMU is calibrated
    if (imu.is_calibrating()) {
        pros::screen::set_pen(0xFF8800);
        pros::screen::print(TEXT_SMALL, 5, 166, "  IMU calibrating... please wait");
        controller.print(1, 0, "IMU calibrating...");
        while (imu.is_calibrating()) pros::delay(50);
        pros::screen::set_pen(0x44CC44);
        pros::screen::print(TEXT_SMALL, 5, 166, "  IMU calibrated!                ");
    }
    pros::delay(500);
    imu.set_heading(0);
    chassis.setPose(0, 0, 0);
    pros::delay(200);

    waitReadyOrCountdown(60, "Start");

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
        pros::screen::print(TEXT_MEDIUM, 5, 5, "Test 1: STATIC DRIFT (10s)");
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 28, "DO NOT TOUCH THE ROBOT!");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 46, "Measures heading drift while stationary.");
        pros::screen::print(TEXT_SMALL, 5, 61, "Healthy IMU drifts < 0.5 deg over 10s.");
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
                pros::screen::print(TEXT_SMALL, 5, 98,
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
        rerun = showTestResult(0, testPassed[0], hl, l1, l2);
    }

    // ─── PREP FOR TEST 2 ────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 2 ===");
    pros::screen::set_pen(0xFF8800);
    pros::screen::print(TEXT_MEDIUM, 5, 28, "NEXT: Motor Vibration Test (5s)");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    pros::screen::print(TEXT_SMALL, 5, 67, "  All 6 drive motors spin at FULL SPEED for 5s");
    pros::screen::print(TEXT_SMALL, 5, 82, "  Tests if motor EMI / vibration corrupts heading");
    pros::screen::print(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0xFF4444);
    pros::screen::print(TEXT_SMALL, 5, 115, "  >> HOLD the robot firmly  -OR-");
    pros::screen::print(TEXT_SMALL, 5, 130, "  >> LIFT it so wheels spin freely");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 148, "  Keep holding until motors stop!");
    controller.print(0, 0, "HOLD ROBOT!");
    waitReadyOrCountdown(60, "HOLD! T2");

    // ═════════════════════════════════════════════════════════════════
    // TEST 2: MOTOR VIBRATION (5 seconds)
    // ═════════════════════════════════════════════════════════════════
    rerun = true;
    while (rerun) {
        testRunCount[1]++;
        logEvent("TEST_START", "MotorVibration", "run_number", (double)testRunCount[1], true, 0,
                 "Starting motor vibration test");

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "Test 2: MOTOR VIBRATION (5s)");
        pros::screen::set_pen(0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, 28, "HOLD ROBOT! Motors at full speed!");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 46, "Measures heading drift from motor EMI/vibration.");
        pros::screen::print(TEXT_SMALL, 5, 61, "Healthy IMU drifts < 1.0 deg under motor load.");
        controller.print(0, 0, "T2: MOTORS ON!");
        controller.print(1, 0, "HOLD FIRMLY!");

        imu.set_heading(0);
        pros::delay(200);
        double headingStart = imu.get_heading();
        maxDeviation = 0.0;

        // Spin all motors
        L1.move_voltage(12000); L2.move_voltage(12000); L3.move_voltage(12000);
        R1.move_voltage(12000); R2.move_voltage(12000); R3.move_voltage(12000);

        for (int i = 0; i < 50; i++) {
            pros::delay(100);
            double h = imu.get_heading();
            double diff = h - headingStart;
            if (diff > 180.0) diff -= 360.0;
            if (diff < -180.0) diff += 360.0;
            if (std::fabs(diff) > maxDeviation) maxDeviation = std::fabs(diff);

            if (i % 5 == 0) {
                int pct = (i + 1) * 2;
                drawProgressBar(5, 82, 470, 10, pct, 0xFF8800, 0x333333);
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 98,
                    "  %.1fs  Heading: %.3f  Drift: %.3f  MaxDev: %.3f     ",
                    (i + 1) * 0.1, h, diff, maxDeviation);
            }

            logEvent("SAMPLE", "MotorVibration", "heading", h, std::fabs(diff) < 1.0, 1.0, "");
        }

        // Stop motors
        L1.move_voltage(0); L2.move_voltage(0); L3.move_voltage(0);
        R1.move_voltage(0); R2.move_voltage(0); R3.move_voltage(0);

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
        rerun = showTestResult(1, testPassed[1], hl, l1, l2);
    }

    // ─── PREP FOR TEST 3 ────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 3 ===");
    pros::screen::set_pen(0x4488FF);
    pros::screen::print(TEXT_MEDIUM, 5, 28, "NEXT: 360 Rotation Accuracy");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    pros::screen::print(TEXT_SMALL, 5, 67, "  Robot turns: 0->90->180->270->0 (PID controlled)");
    pros::screen::print(TEXT_SMALL, 5, 82, "  Checks IMU accuracy at each 90-degree checkpoint");
    pros::screen::print(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_SMALL, 5, 115, "  >> Place robot on FLAT ground");
    pros::screen::print(TEXT_SMALL, 5, 130, "  >> CLEAR the area (needs room to spin)");
    pros::screen::print(TEXT_SMALL, 5, 145, "  >> Step back — do NOT touch during spin");
    controller.print(0, 0, "Set robot down");
    waitReadyOrCountdown(60, "CLEAR! T3");

    // ═════════════════════════════════════════════════════════════════
    // TEST 3: 360° ROTATION ACCURACY
    // ═════════════════════════════════════════════════════════════════
    rerun = true;
    while (rerun) {
        testRunCount[2]++;
        logEvent("TEST_START", "360Rotation", "run_number", (double)testRunCount[2], true, 0,
                 "Starting 360 rotation accuracy test");

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "Test 3: 360 ROTATION ACCURACY");
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 28, "STAND CLEAR — Robot turning!");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 46, "Checks heading accuracy at 90/180/270/0 targets.");
        pros::screen::print(TEXT_SMALL, 5, 61, "Each waypoint should be within 2.0 deg.");
        controller.print(0, 0, "T3: Turning...");

        // Reset BOTH chassis frame AND raw IMU heading to sync them
        imu.set_heading(0);
        chassis.setPose(0, 0, 0);
        pros::delay(200);

        float targets[4] = {90, 180, 270, 0};
        double headings[4]; double errs[4];

        for (int s = 0; s < 4; s++) {
            uint32_t tBefore = pros::millis();
            chassis.turnToHeading(targets[s], 2000, {}, false);
            uint32_t tAfter = pros::millis();
            pros::delay(500);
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

            bool ok = errs[s] < 2.0;
            pros::screen::set_pen(ok ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 82 + s * 18,
                "  %3.0f -> %.1f (imu:%.1f)  err:%.2f  %lums  %s",
                targets[s], chassisHeading, rawIMU, errs[s],
                (unsigned long)(tAfter - tBefore), ok ? "OK" : "HIGH");

            char detail[64];
            snprintf(detail, sizeof(detail), "settle=%lums imu_raw=%.2f",
                     (unsigned long)(tAfter - tBefore), rawIMU);
            logEvent("TEST_DATA", "360Rotation", "waypoint", chassisHeading, ok, 2.0, detail);

            controller.print(1, 0, "%d/4 done", s + 1);
        }

        h90 = headings[0]; h180 = headings[1]; h270 = headings[2]; h360 = headings[3];
        err90 = errs[0]; err180 = errs[1]; err270 = errs[2]; err360 = errs[3];

        testPassed[2] = err360 < 2.0;
        testValues[2] = err360;
        testMaxDev[2] = 0;
        for (int i = 0; i < 4; i++) if (errs[i] > testMaxDev[2]) testMaxDev[2] = errs[i];

        logEvent("TEST_RESULT", "360Rotation", "return_err", err360, testPassed[2], 2.0, "");
        logEvent("TEST_RESULT", "360Rotation", "max_waypoint_err", testMaxDev[2],
                 testMaxDev[2] < 2.0, 2.0, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "Return-to-0 error: %.2f deg (threshold: <2.0)", err360);
        snprintf(l1, sizeof(l1), "Waypoint errors: 90:%.1f  180:%.1f  270:%.1f  0:%.1f",
                 err90, err180, err270, err360);
        snprintf(l2, sizeof(l2), "Worst waypoint error: %.2f deg", testMaxDev[2]);
        rerun = showTestResult(2, testPassed[2], hl, l1, l2);
    }

    // ─── PREP FOR TEST 4 ────────────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== PREPARE FOR TEST 4 (FINAL) ===");
    pros::screen::set_pen(0xFF44FF);
    pros::screen::print(TEXT_MEDIUM, 5, 28, "NEXT: 3x Rotation Consistency");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 52, "WHAT HAPPENS:");
    pros::screen::print(TEXT_SMALL, 5, 67, "  Robot spins 3 complete 360-degree rotations");
    pros::screen::print(TEXT_SMALL, 5, 82, "  Checks if heading error accumulates over time");
    pros::screen::print(TEXT_SMALL, 5, 100, "YOU MUST:");
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_SMALL, 5, 115, "  >> Keep area CLEAR around robot");
    pros::screen::print(TEXT_SMALL, 5, 130, "  >> This is the LAST test");
    pros::screen::print(TEXT_SMALL, 5, 145, "  >> Do NOT touch until complete");
    controller.print(0, 0, "Last test next");
    waitReadyOrCountdown(60, "WAIT! T4");

    // ═════════════════════════════════════════════════════════════════
    // TEST 4: HEADING CONSISTENCY (3 full rotations)
    // ═════════════════════════════════════════════════════════════════
    rerun = true;
    while (rerun) {
        testRunCount[3]++;
        logEvent("TEST_START", "Consistency", "run_number", (double)testRunCount[3], true, 0,
                 "Starting 3x consistency test");

        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "Test 4: 3x ROTATION CONSISTENCY");
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 28, "STAND CLEAR — Robot spinning 3 full rotations!");
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 46, "Measures accumulated error over 3 full spins.");
        pros::screen::print(TEXT_SMALL, 5, 61, "Growing error = systematic drift problem.");
        controller.print(0, 0, "T4: 3x Spins");

        chassis.setPose(0, 0, 0);
        imu.set_heading(0);
        pros::delay(200);

        for (int rot = 0; rot < 3; rot++) {
            controller.print(1, 0, "Spin %d/3...", rot + 1);

            chassis.turnToHeading(90, 1500, {}, false);  pros::delay(300);
            chassis.turnToHeading(180, 1500, {}, false); pros::delay(300);
            chassis.turnToHeading(270, 1500, {}, false); pros::delay(300);
            chassis.turnToHeading(0, 1500, {}, false);   pros::delay(500);

            double hEnd = imu.get_heading();
            double err = hEnd;
            if (err > 180) err = 360 - err;
            rotationErrors[rot] = err;

            bool rotOk = err < 2.0;
            pros::screen::set_pen(rotOk ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 82 + rot * 20,
                "  Rotation %d: heading=%.1f  err=%.2f  %s",
                rot + 1, hEnd, err, rotOk ? "OK" : "HIGH");

            char label[32];
            snprintf(label, sizeof(label), "rotation_%d_err", rot + 1);
            logEvent("TEST_DATA", "Consistency", label, err, rotOk, 2.0, "");

            // Show progress bar for 3 rotations
            drawProgressBar(5, 148, 470, 8, ((rot + 1) * 100) / 3, 0xFF44FF, 0x333333);
        }

        totalAccumulated = rotationErrors[0] + rotationErrors[1] + rotationErrors[2];
        testPassed[3] = totalAccumulated < 3.0;
        testValues[3] = totalAccumulated;

        // Check if error is growing (systematic drift)
        bool growing = (rotationErrors[2] > rotationErrors[0] * 1.5);
        if (growing) {
            logEvent("INSIGHT", "Consistency", "growing_error", 0, false, 0,
                     "Error growing across rotations - possible systematic drift");
        }

        logEvent("TEST_RESULT", "Consistency", "accumulated_err", totalAccumulated,
                 testPassed[3], 3.0, "");

        char hl[80], l1[80], l2[80];
        snprintf(hl, sizeof(hl), "Total accumulated error: %.2f deg (threshold: <3.0)", totalAccumulated);
        snprintf(l1, sizeof(l1), "Per-rotation: R1=%.2f  R2=%.2f  R3=%.2f",
                 rotationErrors[0], rotationErrors[1], rotationErrors[2]);
        snprintf(l2, sizeof(l2), "Trend: %s",
                 growing ? "ERROR GROWING (systematic drift!)" : "Stable (good)");
        rerun = showTestResult(3, testPassed[3], hl, l1, l2);
    }

    // ═════════════════════════════════════════════════════════════════
    // INTERACTIVE FINAL SUMMARY
    // ═════════════════════════════════════════════════════════════════
    int passed = (int)testPassed[0] + (int)testPassed[1] + (int)testPassed[2] + (int)testPassed[3];

    pros::screen::erase();
    pros::screen::set_pen(passed == 4 ? (uint32_t)0x44CC44 : (uint32_t)0xFF8800);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== IMU VALIDATION: %d/4 PASSED ===", passed);

    // Color-coded result for each test
    for (int i = 0; i < 4; i++) {
        pros::screen::set_pen(testPassed[i] ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        char valStr[32];
        if (i == 0) snprintf(valStr, sizeof(valStr), "drift=%.3f", testValues[i]);
        else if (i == 1) snprintf(valStr, sizeof(valStr), "drift=%.3f", testValues[i]);
        else if (i == 2) snprintf(valStr, sizeof(valStr), "err=%.2f", testValues[i]);
        else snprintf(valStr, sizeof(valStr), "sum=%.2f", testValues[i]);

        pros::screen::print(TEXT_SMALL, 5, 28 + i * 17,
            "  %s T%d: %-18s %s  (ran %dx)",
            testPassed[i] ? "PASS" : "FAIL", i + 1, testNames[i], valStr, testRunCount[i]);
    }

    // Overall assessment
    pros::screen::set_pen(0xFFFFFF);
    int totalRuns = testRunCount[0] + testRunCount[1] + testRunCount[2] + testRunCount[3];
    pros::screen::print(TEXT_SMALL, 5, 100, "Total test runs: %d (across 4 tests)", totalRuns);

    // Insight-based recommendations
    pros::screen::set_pen(0xFFFF00);
    int recY = 120;
    if (passed == 4) {
        pros::screen::print(TEXT_SMALL, 5, recY, "IMU placement: EXCELLENT. Ready for competition.");
        logEvent("INSIGHT", "Summary", "overall", (double)passed, true, 4, "All tests passed");
    } else {
        pros::screen::print(TEXT_SMALL, 5, recY, "RECOMMENDATIONS:");
        recY += 16;
        if (!testPassed[0]) {
            pros::screen::print(TEXT_SMALL, 5, recY, "  - Static drift: check level surface, vibration isolation");
            recY += 14;
            logEvent("RECOMMENDATION", "StaticDrift", "action", staticDrift, false, 0.5,
                     "Check mounting level and vibration isolation");
        }
        if (!testPassed[1]) {
            pros::screen::print(TEXT_SMALL, 5, recY, "  - Motor EMI: relocate IMU further from motors");
            recY += 14;
            logEvent("RECOMMENDATION", "MotorVibration", "action", motorDrift, false, 1.0,
                     "Move IMU away from drive motors or add shielding");
        }
        if (!testPassed[2]) {
            pros::screen::print(TEXT_SMALL, 5, recY, "  - Rotation: tighten IMU mounting screws");
            recY += 14;
            logEvent("RECOMMENDATION", "360Rotation", "action", err360, false, 2.0,
                     "Check rigid mounting and screws");
        }
        if (!testPassed[3]) {
            pros::screen::print(TEXT_SMALL, 5, recY, "  - Consistency: possible IMU hardware issue");
            recY += 14;
            logEvent("RECOMMENDATION", "Consistency", "action", totalAccumulated, false, 3.0,
                     "Systematic drift detected - may need IMU replacement");
        }
    }

    // Cross-test insights
    if (!testPassed[0] && !testPassed[1]) {
        logEvent("INSIGHT", "CrossTest", "static_and_motor_fail", 0, false, 0,
                 "Both static and motor tests failed - IMU likely badly positioned");
    }
    if (testPassed[0] && !testPassed[1]) {
        logEvent("INSIGHT", "CrossTest", "motor_only_fail", 0, false, 0,
                 "Static OK but motor fails - EMI interference likely cause");
    }
    if (testPassed[0] && testPassed[1] && !testPassed[2]) {
        logEvent("INSIGHT", "CrossTest", "rotation_only_fail", 0, false, 0,
                 "Passive tests OK but rotation fails - PID tuning or loose mount");
    }

    // Log run count insights
    for (int i = 0; i < 4; i++) {
        if (testRunCount[i] > 1) {
            char detail[64];
            snprintf(detail, sizeof(detail), "%s ran %d times (operator re-ran)",
                     testNames[i], testRunCount[i]);
            logEvent("INSIGHT", testNames[i], "rerun_count", (double)testRunCount[i],
                     testPassed[i], 0, detail);
        }
    }

    logEvent("SESSION", "ALL", "session_end", (double)passed, passed == 4, 4,
             "Validation session complete");

    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, recY + 6, "Full log: /usd/imu_validation.csv");

    controller.print(0, 0, "IMU: %d/4 %s", passed, passed == 4 ? "GOOD" : "CHECK");
    controller.print(1, 0, "See brain screen");

    if (vf) fclose(vf);
}


// ═══════════════════════════════════════════════════════════════════════
// COMBINED PID VALIDATION
// ═══════════════════════════════════════════════════════════════════════
// Runs 7 sub-tests combining lateral moves and angular turns to validate
// both PID controllers working together. Tracks position after each
// move/turn and provides insights on accuracy.
// ═══════════════════════════════════════════════════════════════════════

void combinedPIDValidation() {
    // --- Open log file ---
    FILE* lf = fopen("/usd/combined_pid_val.csv", "w");
    if (lf) {
        fprintf(lf, "timestamp_ms,event_type,test,step,expected_x,expected_y,expected_h,"
                     "actual_x,actual_y,actual_h,pos_err,ang_err,"
                     "x_err,y_err,move_dist,duration_ms,timed_out,battery_mv,detail\n");
    }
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

    // Session-wide counters
    int totalMoves = 0, totalTurns = 0;
    int moveTimeouts = 0, turnTimeouts = 0;
    double totalMoveDist = 0;

    // Use the validated PID values
    lateral_controller.kP = 4.5;
    lateral_controller.kD = 12.0;
    angular_controller.kP = 4.5;
    angular_controller.kD = 16.0;

    // Helper: drain stale touch events
    auto drainTouch = [&]() {
        for (int i = 0; i < 40; i++) {
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status != pros::E_TOUCH_PRESSED &&
                t.touch_status != pros::E_TOUCH_RELEASED) break;
            pros::delay(50);
        }
        pros::delay(200);
    };

    // Helper: wait for READY with 60s countdown
    auto waitForReady = [&](const char* message) {
        drainTouch();
        pros::screen::set_pen(0x44CC44);
        pros::screen::fill_rect(340, 200, 475, 235);
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 370, 211, "READY");
        bool rdy = false;
        for (int sec = 60; sec > 0 && !rdy; sec--) {
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 178,
                "%s in %d s — tap READY     ", message, sec);
            controller.print(1, 0, "%s %ds", message, sec);
            for (int tick = 0; tick < 20 && !rdy; tick++) {
                pros::screen_touch_status_s_t t = pros::screen::touch_status();
                if (t.touch_status == pros::E_TOUCH_PRESSED &&
                    t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                    rdy = true;
                }
                pros::delay(50);
            }
        }
        if (!rdy) {
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_MEDIUM, 5, 178, "Tap READY when repositioned!   ");
            controller.print(1, 0, "Tap READY!");
            while (!rdy) {
                pros::screen_touch_status_s_t t = pros::screen::touch_status();
                if (t.touch_status == pros::E_TOUCH_PRESSED &&
                    t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                    rdy = true;
                }
                pros::delay(50);
            }
        }
        pros::delay(300);
    };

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
    constexpr int NUM_TESTS = 7;

    // Per-test results
    double testPosErr[NUM_TESTS] = {};
    double testAngErr[NUM_TESTS] = {};
    double testMaxStepPosErr[NUM_TESTS] = {};
    bool testCompleted[NUM_TESTS] = {};

    {
        int battMv = pros::battery::get_voltage();
        int battPct = pros::battery::get_capacity();
        char startDetail[128];
        snprintf(startDetail, sizeof(startDetail),
                 "Ang kP=4.5 kD=16 | Lat kP=4.5 kD=12 | Batt=%dmV %d%%",
                 battMv, battPct);
        logEvent("SESSION_START", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                 0, 0, 0, 0, false, startDetail);
    }

    // ─── INITIAL INSTRUCTIONS ───────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== COMBINED PID VALIDATION ===");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 28, "Validates angular + lateral PID working together.");
    pros::screen::print(TEXT_SMALL, 5, 43, "HOW IT WORKS:");
    pros::screen::print(TEXT_SMALL, 5, 56, "  1. Robot runs 7 combo tests (moves + turns)");
    pros::screen::print(TEXT_SMALL, 5, 69, "  2. 1 min gap between tests for repositioning");
    pros::screen::print(TEXT_SMALL, 5, 82, "  3. Each test needs DIFFERENT placement & space");
    pros::screen::print(TEXT_SMALL, 5, 95, "  4. Screen shows WHERE to place & space needed");
    pros::screen::print(TEXT_SMALL, 5, 108, "  5. Hands OFF while robot is moving!");
    pros::screen::set_pen(0xFFFF00);
    pros::screen::print(TEXT_SMALL, 5, 123, "  Ang: kP=4.50 kD=16.00 | Lat: kP=4.50 kD=12.00");
    pros::screen::set_pen(0xFF8800);
    pros::screen::print(TEXT_SMALL, 5, 138, "  FIRST: %s", tests[0].space);
    pros::screen::print(TEXT_SMALL, 5, 151, "  %s", tests[0].place);
    controller.print(0, 0, "Combined PID Val");

    waitForReady("Start");

    // ─── RUN 7 SUB-TESTS ────────────────────────────────────────────
    for (int t = 0; t < NUM_TESTS; t++) {

        // Show test info
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5,
            "Test %d/%d: %s", t + 1, NUM_TESTS, tests[t].name);
        pros::screen::print(TEXT_SMALL, 5, 28, "%s", tests[t].desc);
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 41, "Space: %s", tests[t].space);
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 54, "Running...");
        controller.print(0, 0, "T%d/%d %s", t + 1, NUM_TESTS, tests[t].ctrlName);
        controller.print(1, 0, "Running...");

        // Reset pose at start of each test
        chassis.setPose(0, 0, 0);
        pros::delay(300);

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
                pros::screen::print(TEXT_SMALL, 5, 54,
                    "LOW BATTERY %dmV — results may be inaccurate!", battMv);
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

        // Lambda: execute a move, log position, track error
        auto doMove = [&](float targetX, float targetY, float expX, float expY, float expH,
                          bool forwards, const char* moveDesc) {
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
            chassis.moveToPoint(targetX, targetY, timeout, params, false);
            uint32_t t1 = pros::millis();
            pros::delay(500);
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

            pros::screen::set_pen(pe < 1.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 54 + stepNum * 15,
                "  %s -> (%.1f,%.1f) h=%.1f pe=%.1f\" ae=%.1f",
                moveDesc, p.x, p.y, p.theta, pe, ae);
        };

        auto doTurn = [&](float heading, float expH, const char* turnDesc) {
            stepNum++;
            totalTurns++;
            // Capture position BEFORE turn to measure drift
            lemlib::Pose before = chassis.getPose();
            uint32_t t0 = pros::millis();
            chassis.turnToHeading(heading, TURN_TIMEOUT, {}, false);
            uint32_t t1 = pros::millis();
            pros::delay(300);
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
                chassis.turnToHeading(heading, TURN_RETRY_MS, {}, false);
                uint32_t rt1 = pros::millis();
                pros::delay(200);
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

            pros::screen::set_pen(ae < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
            pros::screen::print(TEXT_SMALL, 5, 54 + stepNum * 15,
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
        int resultY = 54 + (stepNum + 1) * 15;
        if (resultY > 160) resultY = 160;
        pros::screen::set_pen(finalPE < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, resultY,
            "RESULT: pos=(%.1f,%.1f) h=%.1f | pe=%.1f\" ae=%.1f",
            finalP.x, finalP.y, finalP.theta, finalPE, finalAE);

        controller.print(0, 0, "T%d pe=%.1f ae=%.1f", t + 1, finalPE, finalAE);

        // Between tests: show NEXT test's placement requirements
        if (t < NUM_TESTS - 1) {
            // Full between-test info screen
            pros::screen::erase();
            pros::screen::set_pen(0x44CC44);
            pros::screen::print(TEXT_MEDIUM, 5, 5,
                "Test %d DONE | pe=%.1f\" ae=%.1f", t + 1, finalPE, finalAE);

            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 30,
                "NEXT: Test %d/%d - %s", t + 2, NUM_TESTS, tests[t + 1].name);
            pros::screen::print(TEXT_SMALL, 5, 52,
                "%s", tests[t + 1].desc);

            pros::screen::set_pen(0xFF8800);
            pros::screen::print(TEXT_SMALL, 5, 70,
                "PLACEMENT:");
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 85,
                "  Space: %s", tests[t + 1].space);
            pros::screen::print(TEXT_SMALL, 5, 100,
                "  %s", tests[t + 1].place);

            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 120,
                "Pick up robot, place at NEW position,");
            pros::screen::print(TEXT_SMALL, 5, 135,
                "point STRAIGHT, set down, tap READY.");

            pros::screen::set_pen(0xAAAAAA);
            pros::screen::print(TEXT_SMALL, 5, 155,
                "1 min countdown — tap READY when placed.");

            controller.print(0, 0, "Next:%s", tests[t + 1].ctrlName);

            waitForReady("Next test");
        }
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
    if (avgPosErr < 2.0 && avgAngErr < 3.0) {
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
        char battInsight[100];
        snprintf(battInsight, sizeof(battInsight),
                 "BATTERY_END: %dmV %d%%. If < 12000mV results may be degraded.",
                 endBatt, endPct);
        logInsight(battInsight);
    }

    logEvent("SESSION_END", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             0, 0, 0, 0, false, "Combined PID validation complete");

    if (lf) { fflush(lf); fclose(lf); }

    // ─── FINAL SUMMARY SCREEN ───────────────────────────────────────
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    pros::screen::print(TEXT_MEDIUM, 5, 5, "=== COMBINED PID VALIDATION DONE ===");
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 5, 28,
        "Ang kP=4.50 kD=16.00 | Lat kP=4.50 kD=12.00");
    pros::screen::print(TEXT_SMALL, 5, 43,
        "Tests: %d/%d completed", completedCount, NUM_TESTS);

    pros::screen::set_pen(avgPosErr < 2.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
    pros::screen::print(TEXT_SMALL, 5, 60,
        "Avg pos err: %.1f\"  Max: %.1f\" (%s)",
        avgPosErr, maxPosErr, tests[worstPosTest].name);
    pros::screen::set_pen(avgAngErr < 3.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
    pros::screen::print(TEXT_SMALL, 5, 76,
        "Avg ang err: %.1f deg  Max: %.1f deg (%s)",
        avgAngErr, maxAngErr, tests[worstAngTest].name);

    if (closedCount > 0) {
        pros::screen::set_pen(avgClosedErr < 3.0 ? (uint32_t)0x44CC44 : (uint32_t)0xFF4444);
        pros::screen::print(TEXT_SMALL, 5, 94,
            "Closed-loop (squares/rect) avg err: %.1f\"", avgClosedErr);
    }
    if (openCount > 0) {
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 5, 110,
            "Open-loop (L-shapes) avg err: %.1f\"", avgOpenErr);
    }

    // Per-test summary
    pros::screen::set_pen(0xAAAAAA);
    for (int i = 0; i < NUM_TESTS && i < 7; i++) {
        if (!testCompleted[i]) continue;
        pros::screen::print(TEXT_SMALL, 5, 128 + i * 14,
            "T%d %s: pos=%.1f\" ang=%.1f",
            i + 1, tests[i].name, testPosErr[i], testAngErr[i]);
    }

    controller.print(0, 0, "PE:%.1f AE:%.1f", avgPosErr, avgAngErr);
    controller.print(1, 0, "See brain + logs");

    // Wait for user to read, then return
    pros::delay(5000);
}

// ═══════════════════════════════════════════════════════════════════════
// TUNING & VALIDATION MENU
// ═══════════════════════════════════════════════════════════════════════
// Presents a touchscreen menu on the V5 brain that lets the operator
// choose between IMU Validation, Angular PID Tuning, or Lateral PID
// Tuning.  After each tool completes, the menu reappears so the
// operator can run another tool without re-uploading code.
// ═══════════════════════════════════════════════════════════════════════
void tuningMenu() {
    struct MenuBtn {
        int16_t x0, y0, x1, y1;
        uint32_t color;
        const char* label1;
        const char* label2;
    };

    // 3 main choice buttons + EXIT button
    constexpr int NUM_BTNS = 5;
    MenuBtn btns[NUM_BTNS] = {
        { 10,  50, 230, 95,  0x4488FF, "1. IMU",        "   VALIDATION"  },
        {250,  50, 470, 95,  0xFF8800, "2. ANGULAR",    "   PID TUNING"  },
        { 10, 102, 230, 147, 0x44CC44, "3. LATERAL",    "   PID TUNING"  },
        {250, 102, 470, 147, 0xCC44FF, "4. COMBINED",   "   VALIDATION"  },
        {130, 155, 350, 195, 0xFF4444, "5. EXIT",       "   MENU"        },
    };

    auto drawMenu = [&]() {
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, 5, "=== TUNING & VALIDATION MENU ===");

        // Show current PID values from both controllers
        pros::screen::set_pen(0xFFFF00);
        pros::screen::print(TEXT_SMALL, 5, 25,
            "Angular: kP=%.2f kD=%.2f  |  Lateral: kP=%.2f kD=%.2f",
            angular_controller.kP, angular_controller.kD,
            lateral_controller.kP, lateral_controller.kD);
        pros::screen::set_pen(0xAAAAAA);
        pros::screen::print(TEXT_SMALL, 5, 39, "Tap a tool to run. You will return here when done.");

        for (int i = 0; i < NUM_BTNS; i++) {
            pros::screen::set_pen(btns[i].color);
            pros::screen::fill_rect(btns[i].x0, btns[i].y0, btns[i].x1, btns[i].y1);
            pros::screen::set_pen(0xFFFFFF);
            int tx = btns[i].x0 + 10;
            int ty = btns[i].y0 + 6;
            pros::screen::print(TEXT_SMALL, tx, ty, "%s", btns[i].label1);
            pros::screen::print(TEXT_SMALL, tx, ty + 18, "%s", btns[i].label2);
        }

        pros::screen::set_pen(0x888888);
        pros::screen::print(TEXT_SMALL, 5, 205, "Logs saved to SD card after each run.");
        pros::screen::print(TEXT_SMALL, 5, 222, "Update drive.cpp with final PID values.");
    };

    auto detectHit = [&]() -> int {
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        if (t.touch_status == pros::E_TOUCH_PRESSED) {
            for (int i = 0; i < NUM_BTNS; i++) {
                if (t.x >= btns[i].x0 && t.x <= btns[i].x1 &&
                    t.y >= btns[i].y0 && t.y <= btns[i].y1) {
                    return i;
                }
            }
        }
        return -1;
    };

    controller.print(0, 0, "Tuning Menu");
    controller.print(1, 0, "Tap brain screen");

    bool running = true;
    while (running) {
        drawMenu();

        // Wait for a button tap
        int choice = -1;
        while (choice == -1) {
            choice = detectHit();
            pros::delay(50);
        }
        pros::delay(300); // debounce

        switch (choice) {
            case 0:
                // IMU Validation
                controller.print(0, 0, "Running IMU Valid");
                validateIMU();
                // After completion, brief pause so operator can read results
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 222,
                    "Returning to menu in 10s... (tap screen to skip)");
                for (int s = 10; s > 0; s--) {
                    controller.print(1, 0, "Menu in %ds", s);
                    for (int tick = 0; tick < 20; tick++) {
                        pros::screen_touch_status_s_t t = pros::screen::touch_status();
                        if (t.touch_status == pros::E_TOUCH_PRESSED) { s = 1; break; }
                        pros::delay(50);
                    }
                }
                break;

            case 1:
                // Angular PID Tuning
                controller.print(0, 0, "Running Angular");
                guidedAngularPIDTuning();
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 222,
                    "Returning to menu in 10s... (tap screen to skip)");
                for (int s = 10; s > 0; s--) {
                    controller.print(1, 0, "Menu in %ds", s);
                    for (int tick = 0; tick < 20; tick++) {
                        pros::screen_touch_status_s_t t = pros::screen::touch_status();
                        if (t.touch_status == pros::E_TOUCH_PRESSED) { s = 1; break; }
                        pros::delay(50);
                    }
                }
                break;

            case 2:
                // Lateral PID Tuning
                controller.print(0, 0, "Running Lateral");
                guidedLateralPIDTuning();
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 222,
                    "Returning to menu in 10s... (tap screen to skip)");
                for (int s = 10; s > 0; s--) {
                    controller.print(1, 0, "Menu in %ds", s);
                    for (int tick = 0; tick < 20; tick++) {
                        pros::screen_touch_status_s_t t = pros::screen::touch_status();
                        if (t.touch_status == pros::E_TOUCH_PRESSED) { s = 1; break; }
                        pros::delay(50);
                    }
                }
                break;

            case 3:
                // Combined PID Validation
                controller.print(0, 0, "Running Combined");
                combinedPIDValidation();
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 222,
                    "Returning to menu in 10s... (tap screen to skip)");
                for (int s = 10; s > 0; s--) {
                    controller.print(1, 0, "Menu in %ds", s);
                    for (int tick = 0; tick < 20; tick++) {
                        pros::screen_touch_status_s_t t = pros::screen::touch_status();
                        if (t.touch_status == pros::E_TOUCH_PRESSED) { s = 1; break; }
                        pros::delay(50);
                    }
                }
                break;

            case 4:
                // EXIT — show final PID values from both controllers
                running = false;
                pros::screen::erase();
                pros::screen::set_pen(0x44CC44);
                pros::screen::print(TEXT_MEDIUM, 5, 10, "=== CURRENT PID VALUES (in RAM) ===");
                pros::screen::set_pen(0xFFFF00);
                pros::screen::print(TEXT_MEDIUM, 5, 40,
                    "Angular:  kP = %.2f   kD = %.2f",
                    angular_controller.kP, angular_controller.kD);
                pros::screen::print(TEXT_MEDIUM, 5, 65,
                    "Lateral:  kP = %.2f   kD = %.2f",
                    lateral_controller.kP, lateral_controller.kD);
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 100,
                    "Angular kD/kP ratio: %.1f   Lateral kD/kP ratio: %.1f",
                    angular_controller.kD / angular_controller.kP,
                    lateral_controller.kD / lateral_controller.kP);
                pros::screen::set_pen(0xFF8800);
                pros::screen::print(TEXT_SMALL, 5, 125,
                    "These values are in RAM only — lost on power cycle!");
                pros::screen::set_pen(0xFFFFFF);
                pros::screen::print(TEXT_SMALL, 5, 148,
                    "To keep them, update drive.cpp:");
                pros::screen::print(TEXT_SMALL, 5, 165,
                    "  angular_controller: kP=%.2f, kD=%.2f",
                    angular_controller.kP, angular_controller.kD);
                pros::screen::print(TEXT_SMALL, 5, 182,
                    "  lateral_controller: kP=%.2f, kD=%.2f",
                    lateral_controller.kP, lateral_controller.kD);
                pros::screen::print(TEXT_SMALL, 5, 205, "Menu exited. Auton complete.");
                controller.print(0, 0, "A:%.1f/%.1f L:%.1f/%.1f",
                    angular_controller.kP, angular_controller.kD,
                    lateral_controller.kP, lateral_controller.kD);
                controller.print(1, 0, "Update drive.cpp!");
                break;
        }
    }
}


void poseLogger(void*) {
    // Create filename using angular controller kP and kD values with random 4-digit counter
    int counter = 1000 + (rand() % 9000); // generates random 4-digit number (1000-9999)
    
    char filename[100];
    snprintf(filename, sizeof(filename), "/usd/pose_log_kP%.2f_kD%.2f_%04d.txt", 
             angular_controller.kP, angular_controller.kD, counter);
    
    FILE* file = fopen(filename, "w");

    while (true) {

        lemlib::Pose current = chassis.getPose();

        fprintf(file, "%0.2f,%0.2f,%0.2f\n",
                current.x,
                current.y,
                current.theta);

        pros::delay(20);
    }

    fclose(file);
}