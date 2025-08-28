#include "robot/pose.hpp"
#include "globals.h"
#include "Util/Helpers.h"
#include "Constants.h"
#include <cmath>

using namespace Robot;
using namespace Robot::Globals;

using namespace PathFinder;

// Replace with the correct type for your drive motors or encoders
// Example: Motor drive_left; Motor drive_right;
Pose::Pose(float x, float y, float theta) : x(x), y(y), theta(theta) {}

Pose Pose::getCurrentPose() {   
    static float x = 0.0;
    static float y = 0.0;
    static float theta = 0.0;

    int leftPosition = drive_left.get_position();
    int rightPosition = drive_right.get_position();

    float deltaLeft = leftPosition * Constants::kDrive::WHEEL_CIRCUMFERENCE / 360;
    float deltaRight = rightPosition * Constants::kDrive::WHEEL_CIRCUMFERENCE / 360;

    // Calculate robot movement
    float deltaDistance = (deltaLeft + deltaRight) / 2;
    float deltaTheta = (deltaRight - deltaLeft) / Constants::kDrive::DRIVE_WIDTH;

    // Update robot pose
    theta += deltaTheta;
    x += deltaDistance * cos(theta);
    y += deltaDistance * sin(theta);

    return Pose(x, y, theta);
}

Pose Pose::lerp(Pose other, float t) const {
    float newX = (1 - t) * this->x + t * other.x;
    float newY = (1 - t) * this->y + t * other.y;
    return Pose(newX, newY, this->theta);
}

float Pose::getDistance(Pose other) const {
    return sqrt(pow(other.x - this->x, 2) + pow(other.y - this->y, 2));
}

float Pose::getAngle(Pose other) const {
    return atan2(other.y - this->y, other.x - this->x);
}

Pose Pose::rotatePose(double angle) const {
    float newX = this->x * cos(angle) - this->y * sin(angle);
    float newY = this->x * sin(angle) + this->y * cos(angle);
    float newTheta = this->theta + angle;

    return Pose(newX, newY, newTheta);
}

void Pose::setX(float x) {
    this->x = x;
}

void Pose::setY(float y) {
    this->y = y;
}

void Pose::setTheta(float theta) {
    this->theta = theta;
}

float Pose::getX() const {
    return this->x;
}

float Pose::getY() const {
    return this->y;
}

float Pose::getTheta() const {
    return this->theta;
}

void Pose::setPose(float x, float y, float theta) {
    this->x = x;
    this->y = y;
    this->theta = theta;
}

void Pose::resetPose() {
    setPose(0, 0, 0);
}