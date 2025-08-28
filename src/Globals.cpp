#include "globals.h"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/vision.h"

/*
 * Although the following constants belong in their own seperate
 * files(auton.cpp, drivetriain.cpp), they're put here in order to maintain a
 * common location for all of the constants used by the program to belong in.
 * NOTE: This is the location where these variables are put into memory, but
 * they can be otherwise modified throughout the program.
 */

// Defines the objects that are used by the program for each of the individual
// subsystems.

namespace Robot {
namespace Globals {

pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::Controller partner(pros::E_CONTROLLER_PARTNER);

pros::Motor FR(FR_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor FL(FL_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor BL(BL_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor BR(BR_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor TL(TL_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor TR(TR_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor IntakeMotor(INTAKE_PORT, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);

pros::Imu inertial_sensor(DISTANCE_PORT);

// Vision sensor configuration
pros::Optical colorSensor(COLOR_PORT);

pros::vision_signature_s_t RED_SIG =
    pros::c::vision_signature_from_utility(1, -4653, -3619, -4136, 9831, 11725, 10778, 2.5, 0);

pros::vision_signature_s_t BLUE_SIG =
    pros::c::vision_signature_from_utility(2, 9187, 12161, 10674, -375, 1327, 476, 2.5, 0);
pros::vision_signature_s_t BLUE_DARK_SIG =
    pros::c::vision_signature_from_utility(3, -4793, -4173, -4483, 1069, 2765, 1917, 3, 0);

// Pros motor groups - most used by lemlib
pros::MotorGroup drive_left({FL.get_port(), TL.get_port(), BL.get_port()});
pros::MotorGroup drive_right({FR.get_port(), TR.get_port(), BR.get_port()});
pros::MotorGroup drive_({
    FL.get_port(), TL.get_port(), BL.get_port(),
    FR.get_port(), TR.get_port(), BR.get_port()
});

} // namespace Globals

} // namespace Robot
