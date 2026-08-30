#pragma once

#include "robotics/geometry/Vector2D.hpp"

namespace robotics::geometry {

struct Pose2D {
    Vector2D position{};
    double theta{0.0};  // radians
};

}  // namespace robotics::geometry
