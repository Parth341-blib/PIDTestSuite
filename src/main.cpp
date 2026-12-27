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
	R1.set_brake_mode(MOTOR_BRAKE_HOLD);
	R2.set_brake_mode(MOTOR_BRAKE_HOLD);
	R3.set_brake_mode(MOTOR_BRAKE_HOLD);
	L1.set_brake_mode(MOTOR_BRAKE_HOLD);
	L2.set_brake_mode(MOTOR_BRAKE_HOLD);
	L3.set_brake_mode(MOTOR_BRAKE_HOLD);


	R1.set_voltage_limit(12000);
    R2.set_voltage_limit(12000);
    R3.set_voltage_limit(12000);
    L1.set_voltage_limit(12000);
    L2.set_voltage_limit(12000);
    L3.set_voltage_limit(12000);	
}

pros::Controller controller(pros::E_CONTROLLER_MASTER);

//runs when the robot is disabled by the field or competition switch
void disabled() {}

//runs after initialize() and before autonomous() when connected to field or competition switch
void competition_initialize() {}

//runs autonomous in its own task, restarts if robot is re-enabled()
void autonomous() {

}

//runs operator control, restarts if robot is re-enabled
void opcontrol() {
	// Launch tuning suite first � runs until operator taps EXIT
	tuningMenu();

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
		
		//pros::screen::print(TEXT_MEDIUM, 5, 50, "X: %f Y: %f T: %f", current.x, current.y, current.theta);

		pros::screen::print(TEXT_MEDIUM, 5, 50, "X: %0.2f Y: %0.2f T: %0.2f", current.x, current.y, current.theta);

		controller.print(0, 0, "X: %0.2f Y: %0.2f T: %0.2f", current.x, current.y, current.theta);

        lemlib::Pose p = chassis.getPose();

        pros::screen::print(
            TEXT_MEDIUM,
            5,
            80,
            "Y raw: %f",
            p.y
		);
    	double left_mm  = leftSensor.get();
    	double right_mm = rightSensor.get();
    	double left_in  = left_mm  * 0.0393701;
    	double right_in = right_mm * 0.0393701;

		pros::screen::print(
            TEXT_MEDIUM,
            5,
            100,
            "Left Distance: %f",
            left_in
		);

        pros::delay(10);
	}// slower refresh = stable display
	

	
}