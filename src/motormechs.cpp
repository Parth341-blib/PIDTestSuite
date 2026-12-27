#include "main.h"
#include "pistonmechs.h"

pros::Motor I1 (8, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees); //intake motor
pros::Motor I2 (9, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees); //intake motor
pros::Motor I3 (-7, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees); //intake motor



void runIntake() {
	if (controller.get_digital(DIGITAL_R1)) {
		if(!middlegoal_extended) {
			I1.move_velocity(600);
			I2.move_velocity(600);
			I3.move_velocity(600);
		} else {
			I1.move_velocity(250);
			I2.move_velocity(100);
			I3.move_velocity(100);
		}
	}
	else if (controller.get_digital(DIGITAL_L1)) {
		if (!middlegoal_extended) {
			I1.move_velocity(-600);
			I2.move_velocity(-600);
			I3.move_velocity(-600);
		} else {
			I1.move_velocity(-250);
			I2.move_velocity(-100);
			I3.move_velocity(-100);
		}
	}
	else {

		I1.brake();
		I2.brake();
		I3.brake();
	}

}
