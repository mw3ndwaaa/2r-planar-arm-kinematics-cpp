#pragma once

#include <optional>

#include "robotics/geometry/Vector2D.hpp"

namespace robotics::kinematics {

struct JointAngles {
    double theta1{0.0};  // radians
    double theta2{0.0};  // radians
};

struct InverseKinematicsSolutions {
    JointAngles elbow_up{};
    JointAngles elbow_down{};
};

class TwoLinkArm {
public:
    TwoLinkArm(double link1_length, double link2_length);

    [[nodiscard]] robotics::geometry::Vector2D forwardKinematics(
        double theta1,
        double theta2) const noexcept;

    [[nodiscard]] robotics::geometry::Vector2D elbowPosition(double theta1) const noexcept;

    [[nodiscard]] std::optional<InverseKinematicsSolutions> inverseKinematics(
        const robotics::geometry::Vector2D& target) const noexcept;

    [[nodiscard]] bool isReachable(const robotics::geometry::Vector2D& target) const noexcept;

    [[nodiscard]] double maxReach() const noexcept;
    [[nodiscard]] double minReach() const noexcept;
    [[nodiscard]] double link1Length() const noexcept;
    [[nodiscard]] double link2Length() const noexcept;

private:
    double link1_;
    double link2_;
};

}  // namespace robotics::kinematics
