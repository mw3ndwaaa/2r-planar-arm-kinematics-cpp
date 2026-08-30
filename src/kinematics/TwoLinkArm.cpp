#include "robotics/kinematics/TwoLinkArm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace robotics::kinematics {

using robotics::geometry::Vector2D;

TwoLinkArm::TwoLinkArm(double link1_length, double link2_length)
    : link1_{link1_length}, link2_{link2_length} {
    if (link1_length <= 0.0 || link2_length <= 0.0) {
        throw std::invalid_argument("Link lengths must be greater than zero.");
    }
}

Vector2D TwoLinkArm::forwardKinematics(double theta1, double theta2) const noexcept {
    return {
        link1_ * std::cos(theta1) + link2_ * std::cos(theta1 + theta2),
        link1_ * std::sin(theta1) + link2_ * std::sin(theta1 + theta2)
    };
}

Vector2D TwoLinkArm::elbowPosition(double theta1) const noexcept {
    return {link1_ * std::cos(theta1), link1_ * std::sin(theta1)};
}

std::optional<InverseKinematicsSolutions> TwoLinkArm::inverseKinematics(
    const Vector2D& target) const noexcept {
    if (!isReachable(target)) {
        return std::nullopt;
    }

    const double r2 = target.x * target.x + target.y * target.y;
    double cos_theta2 = (r2 - link1_ * link1_ - link2_ * link2_) /
                        (2.0 * link1_ * link2_);

    // Numerical roundoff can push a theoretically valid value slightly outside [-1, 1].
    cos_theta2 = std::clamp(cos_theta2, -1.0, 1.0);

    const double theta2_up = std::acos(cos_theta2);
    const double theta2_down = -theta2_up;

    const auto solve_theta1 = [&](double theta2) {
        const double k1 = link1_ + link2_ * std::cos(theta2);
        const double k2 = link2_ * std::sin(theta2);
        return std::atan2(target.y, target.x) - std::atan2(k2, k1);
    };

    return InverseKinematicsSolutions{
        JointAngles{solve_theta1(theta2_up), theta2_up},
        JointAngles{solve_theta1(theta2_down), theta2_down}
    };
}

bool TwoLinkArm::isReachable(const Vector2D& target) const noexcept {
    constexpr double epsilon = 1e-12;
    const double radius = target.magnitude();
    return radius <= maxReach() + epsilon && radius >= minReach() - epsilon;
}

double TwoLinkArm::maxReach() const noexcept {
    return link1_ + link2_;
}

double TwoLinkArm::minReach() const noexcept {
    return std::abs(link1_ - link2_);
}

double TwoLinkArm::link1Length() const noexcept {
    return link1_;
}

double TwoLinkArm::link2Length() const noexcept {
    return link2_;
}

}  // namespace robotics::kinematics
