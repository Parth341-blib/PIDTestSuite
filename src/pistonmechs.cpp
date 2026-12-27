#include "main.h"
#include "motormechs.h"

pros::adi::Pneumatics matchLoader ('a', false);
pros::adi::Pneumatics hood ('b', false);
pros::adi::Pneumatics middlegoal ('c', false);
pros::adi::Pneumatics descore ('d', false);

bool middlegoal_extended = false;

void MatchLoader() {
    if (controller.get_digital_new_press(DIGITAL_R2)) {
        matchLoader.toggle();
        //C1.set_voltage_limit(127);
    }
}

void Scoring() {
    //if (controller.get_digital_new_press(DIGITAL_L2)) {
    //    hood.toggle();
    //}
    if (controller.get_digital(DIGITAL_L2)) {
        hood.set_value(true);   // button held → hood up
    } else {
        hood.set_value(false);  // button released → hood down

    }
}

void Descore() {
    if (controller.get_digital_new_press(DIGITAL_A)) {
        descore.toggle();
    }
}

void Middlegoal() {
    if (controller.get_digital(DIGITAL_B)) {
        middlegoal.set_value(true);
        middlegoal_extended = true;
    } else {
        middlegoal.set_value(false);
        middlegoal_extended = false;
    }
}