#include "robot/drivetrain.h"
#include "globals.h"
#include "Constants.h"
#include "Util/Helpers.h"
#include "robot/pose.hpp"
#include "robot/path.hpp"
#include <cmath>
#define DEFAULT_DELAY_LENGTH 15

using namespace Robot;
using namespace Robot::Globals;
using namespace PathFinder;

Drivetrain::Drivetrain() {}

void Drivetrain::run(std::string driveMode) {
    if(driveMode == "arcade") {
        // Get joystick values
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X) * Constants::kController::TURN_SENSATIVITY;

        // Apply dead zone
        if (std::abs(leftY) < Constants::kController::DEAD_ZONE) {
            leftY = 0;
        }
        if (std::abs(rightX) < Constants::kController::TURN_DEAD_ZONE) {
            rightX = 0;
        }

        // Set motor speeds
        arcadeDrive(leftY, rightX);
    } else if(driveMode == "tank") {
        // Get joystick values
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // Apply dead zone
        if (std::abs(leftY) < Constants::kController::DEAD_ZONE) {
            leftY = 0;
        }
        if (std::abs(rightY) < Constants::kController::DEAD_ZONE) {
            rightY = 0;
        }

        // Set motor speeds
        setDriveSpeed(leftY, rightY);
    } else {
        // Invalid drive mode, stop the robot
        setDriveSpeed(0, 0);
    }

    // Delay to allow for smoother operation
    pros::delay(DEFAULT_DELAY_LENGTH);
}

void Drivetrain::setDriveSpeed(int leftSpeed, int rightSpeed) {
    drive_left.move_velocity(leftSpeed);
    drive_right.move_velocity(rightSpeed);
}

void Drivetrain::driveToPosition(double position, double speed) {
    drive_left.move_absolute(position, speed);
    drive_right.move_absolute(position, speed);
}

void Drivetrain::arcadeDrive(double linearVelocity, double angularVelocity) {
    double v_left = linearVelocity- (angularVelocity * Constants::kDrive::WHEEL_BASE / 2.0);
    double v_right = linearVelocity + (angularVelocity * Constants::kDrive::WHEEL_BASE / 2.0);
    
    setDriveSpeed(v_left, v_right);
}

void Drivetrain::driveToPose(PathFinder::Pose targetPose, double speedScalar, double tolerance) {
    Pose currentPose = Pose::getCurrentPose();
    double distanceToTarget = currentPose.getDistance(targetPose);

    while (distanceToTarget > tolerance) {
        currentPose = Pose::getCurrentPose();
        distanceToTarget = currentPose.getDistance(targetPose);
        double angleToTarget = currentPose.getAngle(targetPose);
        double angleError = angleToTarget - currentPose.theta;

        // Normalize angle error to the range [-180, 180]
        while (angleError > 180) angleError -= 360;
        while (angleError < -180) angleError += 360;

        // Proportional control for linear and angular velocities
        double linearVelocity = std::min(speedScalar * distanceToTarget, Constants::kController::MAX_SPEED);
        double angularVelocity = std::min(2.0 * angleError, Constants::kController::MAX_SPEED); // Gain of 2.0 for angular velocity

        arcadeDrive(linearVelocity, angularVelocity);

        pros::delay(DEFAULT_DELAY_LENGTH);
    }

    stop(); // Stop the robot when within tolerance
}

void Drivetrain::followPath(PathFinder::Path path) {
    for (auto& point : path.points) {
        Pose targetPose = point.pointToPose(point);
        driveToPose(targetPose, Constants::kPathFinder::DEFAULT_MAX_SPEED, Constants::kPathFinder::DEFAULT_TOLERANCE);
    }
    stop(); // Stop the robot after following the path
}