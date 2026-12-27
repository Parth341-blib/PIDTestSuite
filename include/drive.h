#include "main.h"
#include <cmath>

void arcade();
void resetOdom();

// Distance sensor angle correction function
// Takes current angle and sensor choice ('L' or 'R')
// Expected distance from wall: 24 units
// Returns corrected angle based on sensor reading
double correctAngleFromDistanceSensor(double currentAngle, char sensorSide);

extern lemlib::Chassis chassis;
extern pros::IMU imu;

extern pros::Motor L1;
extern pros::Motor L2;
extern pros::Motor L3;

extern pros::Motor R1;
extern pros::Motor R2;
extern pros::Motor R3; 


extern pros::Distance leftSensor;
extern pros::Distance rightSensor;

extern lemlib::ControllerSettings lateral_controller;
extern pros::Rotation verticalEncoder;
extern lemlib::ControllerSettings angular_controller;


extern double measureDistance();