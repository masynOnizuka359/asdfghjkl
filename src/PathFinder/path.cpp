#include "robot/path.hpp"
#include "Globals.h"
#include "Util/Helpers.h"
#include "Constants.h"
#include <cmath>

using namespace Robot;
using namespace Robot::Globals;

using namespace PathFinder;

double wrapAngle(double angle) {
    angle = fmod(angle, 360.0);
    return angle <= 0 ? angle + 360.0 : angle;
}

void setTangent(Point &point, double tangX, double tangY) {
    point.tangentVector.x = tangX;
    point.tangentVector.y = tangY;
}

Point generatePoint(double x, double y, double desiredHeading, double tangentStrength = 5.0) {
    double trueDesiredHeading = std::abs(360.0 - desiredHeading + 90.0);
    double angleRad = trueDesiredHeading * M_PI / 180.0;

    double dirX = cos(angleRad);
    double dirY = sin(angleRad);

    double tangVecX = dirX * tangentStrength;
    double tangVecY = dirY * tangentStrength;

    return Point(x, y, tangVecX, tangVecY);
}

Point Point::getPoint() {
    return Point(this->x, this->y, this->tangentVector.x, this->tangentVector.y);
}

Point hermiteSpline(const Point &p1, const Point &p2, const Vector2 &tang1, const Vector2 &tang2, double t) {
    double t2 = t * t;
    double t3 = t2 * t;

    double h1 = 2 * t3 - 3 * t2 + 1;
    double h2 = -2 * t3 + 3 * t2;
    double h3 = t3 - 2 * t2 + t;
    double h4 = t3 - t2;

    double x = h1 * p1.x + h2 * p2.x + h3 * tang1.x + h4 * tang2.x;
    double y = h1 * p1.y + h2 * p2.y + h3 * tang1.y + h4 * tang2.y;

    return Point(x, y);
}

std::vector<Point> generateSpline(const std::vector<Point> &points, int samplesPerSegment) {
    std::vector<Point> result;
    if (points.size() < 2) return result;

    for (size_t i = 0; i < points.size() - 1; ++i) {
        const Point &p1 = points[i];
        const Point &p2 = points[i + 1];
        const Vector2 &t1 = p1.tangentVector;
        const Vector2 &t2 = p2.tangentVector;
    
        for (int j = 0; j < samplesPerSegment; ++j) {
            double t = static_cast<double>(j) / samplesPerSegment;
            result.push_back(hermiteSpline(p1, p2, t1, t2, t));
        }
    }

    result.push_back(points.back()); // add last point
    return result;
}

Pose Point::pointToPose(Point point) {
    float angle = atan2(point.tangentVector.y - point.y, point.tangentVector.x - point.x);
    return Pose(point.x, point.y, angle);
}