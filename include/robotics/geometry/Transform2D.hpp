#pragma once

#include <cmath>

#include "robotics/geometry/Pose2D.hpp"

namespace robotics::geometry {

class Transform2D {
public:
    Transform2D() = default;
    explicit Transform2D(const Pose2D& pose) : translation_{pose.position}, theta_{pose.theta} {}
    Transform2D(Vector2D translation, double theta) : translation_{translation}, theta_{theta} {}

    [[nodiscard]] Vector2D apply(const Vector2D& point) const noexcept {
        const double c = std::cos(theta_);
        const double s = std::sin(theta_);
        return {
            c * point.x - s * point.y + translation_.x,
            s * point.x + c * point.y + translation_.y
        };
    }

    [[nodiscard]] Pose2D apply(const Pose2D& pose) const noexcept {
        return {apply(pose.position), pose.theta + theta_};
    }

    [[nodiscard]] Transform2D inverse() const noexcept {
        const double c = std::cos(theta_);
        const double s = std::sin(theta_);
        const Vector2D inverted_translation{
            -c * translation_.x - s * translation_.y,
             s * translation_.x - c * translation_.y
        };
        return {inverted_translation, -theta_};
    }

    [[nodiscard]] const Vector2D& translation() const noexcept { return translation_; }
    [[nodiscard]] double rotation() const noexcept { return theta_; }

private:
    Vector2D translation_{};
    double theta_{0.0};
};

}  // namespace robotics::geometry
