#include "main.h"
#include "drive.h"
#include "auton.h"
#include "pistonmechs.h"
#include "selector.h"
#include "motormechs.h"
#include "lemlib/api.hpp"

//runs as soon as the program is started, blocks all other competition modes
void initialize() {
	//autonSelector();
	chassis.calibrate();
	//set motors to coast after auton
	R1.set_brake_mode(MOTOR_BRAKE_COAST);
	R2.set_brake_mode(MOTOR_BRAKE_COAST);
	R3.set_brake_mode(MOTOR_BRAKE_COAST);

	L1.set_brake_mode(MOTOR_BRAKE_COAST);
	L2.set_brake_mode(MOTOR_BRAKE_COAST);
	L3.set_brake_mode(MOTOR_BRAKE_COAST);

	I1.set_brake_mode(MOTOR_BRAKE_COAST);
	I2.set_brake_mode(MOTOR_BRAKE_COAST);


	R1.set_voltage_limit(12000);
    R2.set_voltage_limit(12000);
    R3.set_voltage_limit(12000);
    L1.set_voltage_limit(12000);
    L2.set_voltage_limit(12000);
    L3.set_voltage_limit(12000);	

	imu.reset();
}

pros::Controller controller(pros::E_CONTROLLER_MASTER);

//runs when the robot is disabled by the field or competition switch
void disabled() {}

//runs after initialize() and before autonomous() when connected to field or competition switch
void competition_initialize() {}

//runs autonomous in its own task, restarts if robot is re-enabled()
void autonomous() {
	//resetOdom();
	/*if (alliance == "red" && side == "left") {
        redLeftSide2();
    }
    else if (alliance == "red" && side == "right") {
        redRightSide();
    }
    else if (alliance == "blue" && side == "left") {
        redLeftSide2();
    }
    else if (alliance == "blue" && side == "right") {
        redRightSide();
    }*/


    // --- Tuning & Validation Menu ---
    // Interactive touchscreen menu: IMU Validation, Angular PID, Lateral PID
    // Returns to menu after each tool completes. Tap EXIT to end.
    // tuningMenu();

    // --- Normal auton (uncomment when done testing) ---
    // pros::Task logger(poseLogger);
    // pros::delay(2000);
    // angularPIDTuning();
    // pros::delay(2000);
    // logger.remove();  
}

//runs operator control, restarts if robot is re-enabled
void opcontrol() {

	// --- Tuning & Validation Menu ---
	// Interactive touchscreen menu: IMU Validation, Angular PID, Lateral PID
	// Returns to menu after each tool completes. Tap EXIT to end.
	tuningMenu();
	/*
	chassis.setPose(0, 0, 0);
	verticalEncoder.reset();  // Reset the tracking wheel encoder
	pros::delay(200);         // Wait for initialization
	
	while (true) {
		pros::screen::erase();
		
		arcade();
		runIntake();
		Descore();
		Scoring();
		MatchLoader();
		Middlegoal();
		
		lemlib::Pose current = chassis.getPose();
		
		//pros::screen::print(TEXT_MEDIUM, 1, "X: %f Y: %f T: %f", current.x, current.y, current.theta);

		pros::screen::print(TEXT_MEDIUM, 4, "X: %0.2f Y: %0.2f T: %0.2f", current.x, current.y, current.theta);

		controller.print(0, 0, "X: %0.2f Y: %0.2f T: %0.2f", current.x, current.y, current.theta);

        lemlib::Pose p = chassis.getPose();

        pros::screen::print(
            TEXT_MEDIUM,
            1,
            "Y raw: %f",
            p.y
);
        pros::delay(10);
	}// slower refresh = stable display
	
*/
	
}