#pragma once

#include "robot/pose.hpp"
#include "globals.h"
#include "Util/Helpers.h"
#include "Constants.h"
#include <cmath>

#include <iostream>
#include <vector>
#include <cmath>

using namespace Robot;
using namespace Robot::Globals;

namespace PathFinder{
    struct Vector2 {
        double x;
        double y;
    };

    class Point {
        public:
            double x;
            double y;
            Vector2 tangentVector;

            Point(double x_, double y_, double vecX = 0, double vecY = 0)
                : x(x_), y(y_), tangentVector{vecX, vecY} {}
        
            double wrapAngle(double angle);
        
            void setTangent(Point &point, double tangX, double tangY);
        
            Point generatePoint(double x, double y, double desiredHeading, double tangentStrength = 5.0);

            Point getPoint();

            Pose pointToPose(Point point);
    };

    class Path {
        public:
        std::vector<Point> points;

        Path(const std::vector<Point>& pts) : points(pts) {}

        void addPoint(const Point& point) {
            points.push_back(point);
        }

        Point hermiteSpline(const Point &p1, const Point &p2, const Vector2 &tang1, const Vector2 &tang2, double t);
        
        std::vector<Point> generateSpline(const std::vector<Point> &points, int samplesPerSegment);

        void clear() {
            points.clear();
        }

        size_t size() const {
            return points.size();
        }

        Point getPoint(size_t index) const {
            if (index < points.size()) {
                return points[index];
            }
            throw std::out_of_range("Index out of range");
        }
    };
}