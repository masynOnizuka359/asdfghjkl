// Header guard - Ensures that the header file will not get double imported.
#pragma once
#include <string>
#include "globals.h"
#include "Constants.h"
#include "robot/pose.hpp"
#include "robot/path.hpp"

/**
 * @file drivetrain.h
 * @brief Contains the declaration of the Drivetrain class.
 */
using namespace Robot::Globals;
using namespace PathFinder;

namespace Robot {

/**
 * @class Drivetrain
 * @brief Represents the drivetrain of the robot.
 *
 * The Drivetrain class is responsible for controlling the movement of the
 * robot's drivetrain. It provides functions to interpret joystick inputs and
 * convert them into appropriate drivetrain movements. The drivetrain can be
 * controlled using different drive modes, such as tank drive or arcade drive.
 *
 * The Drivetrain class also allows setting and retrieving the dead zone value
 * for the joystick. The dead zone is a range around the joystick's resting
 * position where no movement is registered. By adjusting the dead zone value,
 * the sensitivity of the joystick inputs can be fine-tuned.
 */
class Drivetrain {
   public:
      /**
       * @brief Initializes the Drivetrain object.
       *
       * This constructor is responsible for initializing the Drivetrain object and setting default values.
       */

      Drivetrain();
      /**
       * @brief Runs the drivetrain control loop.
       *
       * This function continuously reads joystick inputs and updates the drivetrain motors accordingly.
       * It should be called in a loop to ensure smooth and responsive control of the robot's movement.
       *
       * @param driveMode The drive mode to use ("tank" or "arcade"). Default is "arcade".
       */
      void run(std::string driveMode = "arcade");

      void setDriveSpeed(int leftSpeed, int rightSpeed);
      void driveToPosition(double position, double speed);

      void arcadeDrive(double linearVelocity, double angularVelocity);

      void driveToPose(PathFinder::Pose targetPose, double speedScalar, double tolerance = Constants::kPathFinder::DEFAULT_TOLERANCE);

      void followPath(PathFinder::Path path);

      void stop() {
         setDriveSpeed(0, 0);
      }
};

} // namespace Robot