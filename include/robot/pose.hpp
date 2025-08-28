#pragma once
#include <string>


namespace PathFinder {
/**
 * @brief A pose in 2D space
 *
 * A pose is a position and heading in 2D space.
 * Representing a pose as a single object makes it easier to work with,
 * especially in motion algorithms and position tracking.
 *
 * The Pose class overloads operators so you can easily add, subtract, multiply, etc.
 */
class Pose {
    public: /////////////////CREATE PURE PURSUIT WITH VECTORS AND LOOK AHEAD
        float x;
        float y;
        float theta;

        Pose(float x, float y, float theta = 0);

        static Pose getCurrentPose();

        Pose operator+(const Pose& other) const;
        Pose operator-(const Pose& other) const;
        float operator*(const Pose& other) const;
        Pose operator*(const float& other) const;
        Pose operator/(const float& other) const;

        Pose lerp(Pose other, float t) const;

        float getDistance(Pose other) const;

        float getAngle(Pose other) const;

        Pose rotatePose(double angle) const;

        void setX(float x);
        void setY(float y);
        void setTheta(float theta);

        float getX() const;
        float getY() const;
        float getTheta() const;

        void setPose(float x, float y, float theta);

        void resetPose();

        
};
}
