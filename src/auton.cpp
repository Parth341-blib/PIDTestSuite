#include "main.h"
#include "drive.h"
#include "pistonmechs.h"
#include "motormechs.h"
#include "drive.h"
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





void skillsAuton(){
    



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