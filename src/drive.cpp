#include "main.h"
#include "drive.h"
#include <cmath>



pros::Distance leftSensor  (6); // left sensor on smart port 2
pros::Distance rightSensor (16); // right sensor on smart port 3
// stops here


signed char R1port = 18;
signed char R2port = 19;
signed char R3port = 20;

signed char L1port = -13;
signed char L2port = -14;
signed char L3port =  -11;
   


pros::IMU imu (17);

float trackWidth = 11;
float wheelBase = 10;

pros::Motor R1 (R1port, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor R2 (R2port, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor R3 (R3port, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);

pros::Motor L1 (L1port, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor L2 (L2port, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor L3 (L3port, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
// All the subsystems have a header file where their objects are defined.


void initialize_motors() {
    //set voltage limits for all motors
    R1.set_voltage_limit(12000);
    R2.set_voltage_limit(12000);
    R3.set_voltage_limit(12000);
    L1.set_voltage_limit(12000);
    L2.set_voltage_limit(12000);
    L3.set_voltage_limit(12000);

    
}
pros::MotorGroup right_motors ({R1port, R2port, R3port}); // Creates a motor group that takes R1-3ports as parameters
pros::MotorGroup left_motors ({L1port, L2port, L3port});  // Creates a motor group that takes L1-3ports as parameters

//The V5 port for the rotation sensor on the vertical tracking wheel
pros::Rotation verticalEncoder(-10);

//lemlib::TrackingWheel horizontalTrackingWheel (&horizontalEncoder, 10, -1.5); //encoder, diameter, gear ratio
lemlib::TrackingWheel verticalTrackingWheel (&verticalEncoder,lemlib::Omniwheel::NEW_275,0); //encoder, diameter, gear ratio

lemlib::Drivetrain drivetrain(
    &left_motors, // left motor group
    &right_motors, // right motor group
    trackWidth, //track width
    lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
    450, // drivetrain rpm is 450
    -2 // horizontal drift is 2 (for now)
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(
    5.5, // proportional gain (kP)
    0, // integral gain (kI)
    22,
    0, // anti windup
    1, // small error range, in degrees
    150, // small error range timeout, in milliseconds
    2, // large error range, in degrees
    300, // large error range timeout, in milliseconds
    30// maximum acceleration (slew) 
);

// angular PID controller
lemlib::ControllerSettings angular_controller (
    5.0, // proportional gain (kP)
    0,// integral gain (kI)
    20.0, // derivative gain (kD) 
    3, // anti windup
    1, // small error range, in inches
    100, // small error range timeout, in milliseconds
    3, // large error range, in inches
    500, // large error range timeout, in milliseconds
    20 
);

lemlib::OdomSensors sensors(
    &verticalTrackingWheel, // vertical tracking wheel
    nullptr, // no second vertical tracking wheel, set to nullptr
    nullptr, // horizontal tracking wheel
    nullptr, // no second horizontal tracking wheel, set to nullptr
    &imu); // IMU

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(
    32, // joystick deadband out of 127
    64, // minimum power output needed for drivetrain to move, out of 127
    1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(
    6, // joystick deadband out of 127
    100, // minimum power output needed for drivetrain to move, out of 127
    1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis (drivetrain, lateral_controller, angular_controller, sensors, &throttle_curve, &steer_curve);

void arcade() {
    initialize_motors();
	int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
	int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    //pros::screen::print(TEXT_MEDIUM, 2, "Right X: %d", rightX);
    //pros::screen::print(TEXT_MEDIUM, 3, "Left Y: %d", leftY);
	chassis.arcade(leftY, // throttle
					rightX, // steer
					true, // enable drive curves
					0.75 // slightly prioritize steering
	);
}

void resetOdom() {
    verticalEncoder.reset();
}

double measureDistance(){
    
    double left_mm  = leftSensor.get();
    double right_mm = rightSensor.get();
    double left_in  = left_mm  * 0.0393701;
    double right_in = right_mm * 0.0393701;

    double total = left_in + right_in + 10;

    if (total < 143.4){
        pros::screen::print(TEXT_MEDIUM, 1,
            "Distance is too short Total: %.2f", total
        );
        return -1.0;
    }
    else if (total >= 143.4 && total <= 143.6){
        pros::screen::print(TEXT_MEDIUM, 1,
            "Already good enough. Total: %.2f", total
        );
        return 0.0;
    } else {
        double theta_radians = acos((143.6)/total);
        double theta_degrees = theta_radians * (180.0/3.14159);
    

        theta_degrees *= 1.9;

        chassis.setPose(0, 0, theta_degrees);
        pros::delay(100);
        chassis.turnToHeading(0, 1000);
        pros::delay(100);

        double left2_mm = leftSensor.get();
        double right2_mm = rightSensor.get();
        double left2_in = left2_mm * 0.0393701;
        double right2_in = right2_mm * 0.0393701;
        
        double total2 = left2_in + right2_in + 10;
        double y = 73.875 - (left2_in + 4.5);

        pros::screen::print(TEXT_MEDIUM, 1,
            "Y: %.2f  Theta: %.2f", y, theta_degrees
        );

        if(total < total2){
            chassis.turnToHeading(2 * theta_degrees, 1000);
        }
        return theta_degrees;
    }
}

/*
double measureDistance(){
    double left_mm  = leftSensor.get();
    double right_mm = rightSensor.get();
    double left_in  = left_mm  * 0.0393701;
    double right_in = right_mm * 0.0393701;

    double total = left_in + right_in + 10;

    if (total < 143.4){
        pros::screen::print(TEXT_MEDIUM, 1,
            "Distance is too short Total: %.2f", total
        );
        return -1.0;
    }
    else if (total >= 143.4 && total <= 143.6){
        pros::screen::print(TEXT_MEDIUM, 1,
            "Already good enough. Total: %.2f", total
        );
        return 0.0;
    } else {
        double theta_radians = acos((143.6)/total);
        double theta_degrees = theta_radians * (180.0/3.14159);

        double imu_heading = chassis.getPose().theta;
        if (imu_heading > 180) imu_heading -= 360;
        if (imu_heading < 0) {
            theta_degrees = -theta_degrees;
        }

        chassis.setPose(0, 0, theta_degrees);
        pros::delay(100);
        chassis.turnToHeading(0, 1000);
        pros::delay(100);

        double left2_mm = leftSensor.get();
        double left2_in = left2_mm * 0.0393701;
        double y = 73.875 - (left2_in + 4.5);

        pros::screen::print(TEXT_MEDIUM, 1,
            "Y: %.2f  Theta: %.2f", y, theta_degrees
        );
        return y;
    }
}
*/