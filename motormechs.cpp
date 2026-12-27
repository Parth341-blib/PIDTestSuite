#include "main.h"
#include "pistonmechs.h"

pros::Motor I1 (-8, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees); //intake motor
pros::Motor I2 (-9, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees); //intake motor
pros::Motor I3 (-7, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees); //intake motor



void runIntake() {
	if (controller.get_digital(DIGITAL_R1)) {
		I1.move_velocity(600);
		I2.move_velocity(600); // This is 600 because it's a 600rpm motor
		I3.move_velocity(600);
	}
	else if (controller.get_digital(DIGITAL_L1)) {
		// Reduce reverse intake speed to -300 when middlegoal piston is down
		if (middlegoal.is_extended()) {
			I1.move_velocity(-300);
			I2.move_velocity(-300);
			I3.move_velocity(-300);
		} else {
			I1.move_velocity(-600);
			I2.move_velocity(-600);
			I3.move_velocity(-600);
		}
	}
	else if (controller.get_digital(DIGITAL_LEFT)) {
		I1.move_velocity(-300);
		I2.move_velocity(-300);
		I3.move_velocity(-300);
	}
	else if (controller.get_digital(DIGITAL_RIGHT)) {
		I1.move_velocity(300);
		I2.move_velocity(300);
		I3.move_velocity(300);
	}
	else {
		I1.move_velocity(0);
		I2.move_velocity(0);
		I3.move_velocity(0);
	}
}
