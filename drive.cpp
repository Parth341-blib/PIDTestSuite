#include "main.h"
#include "drive.h"
#include <cmath>

//Distance senssor testing starts here
constexpr double FRONT_OFFSET = 8.0;
constexpr double LEFT_OFFSET  = 7.25;
constexpr double RIGHT_OFFSET = 7.25;

// Expected perpendicular distance from wall (in inches)
constexpr double EXPECTED_DISTANCE = 24.0;

// Field wall positions (in inches)
constexpr double FIELD_TOP_Y    = 72.0; // adjust for your field
constexpr double FIELD_LEFT_X   = 0.0;
constexpr double FIELD_RIGHT_X  = 72.0;

pros::Distance frontSensor (21); // front sensor on smart port 1
pros::Distance leftSensor  (22); // left sensor on smart port 2
pros::Distance rightSensor (23); // right sensor on smart port 3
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
lemlib::TrackingWheel verticalTrackingWheel (&verticalEncoder,lemlib::Omniwheel::NEW_275, -2); //encoder, diameter, gear ratio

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
    4.5, // proportional gain (kP)
    0, // integral gain (kI)
    12, // derivative gain (kD)
    0, // anti windup
    0, // small error range, in inches
    0, // small error range timeout, in milliseconds
    0, // large error range, in inches
    0, // large error range timeout, in milliseconds
    0 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller (
    4.5, // proportional gain (kP)
    0, // integral gain (kI)
    16, // derivative gain (kD) - increased to dampen oscillations
    0, // anti windup
    0, // small error range, in degrees
    0, // small error range timeout, in milliseconds
    0, // large error range, in degrees
    0, // large error range timeout, in milliseconds
    0 // maximum acceleration (slew) 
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

// Distance sensor angle correction function
// Creates a right triangle with:
//   - Hypotenuse: actual distance reading from sensor
//   - Adjacent leg (perpendicular to wall): expected distance (24 units)
//   - Calculates the angle theta between actual and expected
// Then adjusts the current angle by this correction
double correctAngleFromDistanceSensor(double currentAngle, char sensorSide) {
    // Get the actual distance reading
    double actualDistance = 0;
    
    if (sensorSide == 'L' || sensorSide == 'l') {
        actualDistance = leftSensor.get() / 25.4;  // Convert mm to inches
    } else if (sensorSide == 'R' || sensorSide == 'r') {
        actualDistance = rightSensor.get() / 25.4;  // Convert mm to inches
    } else {
        return currentAngle;  // Invalid sensor choice, return unchanged
    }
    
    // Check if distance is valid (greater than expected distance)
    if (actualDistance <= EXPECTED_DISTANCE) {
        return currentAngle;  // Too close or invalid reading
    }
    
    // Calculate correction angle using arccos
    // cos(theta) = adjacent / hypotenuse = EXPECTED_DISTANCE / actualDistance
    double cosTheta = EXPECTED_DISTANCE / actualDistance;
    
    // Clamp to valid range [-1, 1] to avoid numerical errors
    if (cosTheta > 1.0) cosTheta = 1.0;
    if (cosTheta < -1.0) cosTheta = -1.0;
    
    // Calculate angle in radians
    double thetaRadians = acos(cosTheta);
    
    // Convert to degrees
    double thetaDegrees = thetaRadians * (180.0 / M_PI);
    
    // Apply correction based on which sensor
    // Left sensor: robot tilted right, so subtract correction
    // Right sensor: robot tilted left, so add correction
    if (sensorSide == 'L' || sensorSide == 'l') {
        return currentAngle - thetaDegrees;
    } else {
        return currentAngle + thetaDegrees;
    }
}
