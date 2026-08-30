#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>

#include "robotics/geometry/Transform2D.hpp"
#include "robotics/kinematics/TwoLinkArm.hpp"

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTolerance = 1e-9;
int failures = 0;

void expectNear(double actual, double expected, double tolerance, const std::string& name) {
    if (std::abs(actual - expected) > tolerance) {
        std::cerr << "[FAIL] " << name << ": expected " << expected
                  << ", got " << actual << '\n';
        ++failures;
    } else {
        std::cout << "[PASS] " << name << '\n';
    }
}

void expectTrue(bool condition, const std::string& name) {
    if (!condition) {
        std::cerr << "[FAIL] " << name << '\n';
        ++failures;
    } else {
        std::cout << "[PASS] " << name << '\n';
    }
}
}  // namespace

int main() {
    using robotics::geometry::Pose2D;
    using robotics::geometry::Transform2D;
    using robotics::geometry::Vector2D;
    using robotics::kinematics::TwoLinkArm;

    // Vector2D
    const Vector2D a{3.0, 4.0};
    expectNear(a.magnitude(), 5.0, kTolerance, "Vector magnitude");
    expectNear(a.distanceTo({0.0, 0.0}), 5.0, kTolerance, "Vector distance");

    // Transform2D: 90-degree rotation followed by translation (1, 2)
    const Transform2D transform{{1.0, 2.0}, kPi / 2.0};
    const auto transformed = transform.apply(Vector2D{1.0, 0.0});
    expectNear(transformed.x, 1.0, kTolerance, "Transform X");
    expectNear(transformed.y, 3.0, kTolerance, "Transform Y");

    const auto recovered = transform.inverse().apply(transformed);
    expectNear(recovered.x, 1.0, kTolerance, "Inverse transform X");
    expectNear(recovered.y, 0.0, kTolerance, "Inverse transform Y");

    // Two-link arm
    const TwoLinkArm arm{1.0, 1.0};
    const auto straight = arm.forwardKinematics(0.0, 0.0);
    expectNear(straight.x, 2.0, kTolerance, "FK straight-arm X");
    expectNear(straight.y, 0.0, kTolerance, "FK straight-arm Y");

    const auto vertical = arm.forwardKinematics(kPi / 2.0, 0.0);
    expectNear(vertical.x, 0.0, 1e-8, "FK vertical-arm X");
    expectNear(vertical.y, 2.0, kTolerance, "FK vertical-arm Y");

    expectTrue(arm.isReachable({1.0, 1.0}), "Reachable target detection");
    expectTrue(!arm.isReachable({3.0, 0.0}), "Unreachable target detection");

    const Vector2D target{1.0, 1.0};
    const auto ik = arm.inverseKinematics(target);
    expectTrue(ik.has_value(), "IK returns solutions");

    if (ik) {
        const auto up = arm.forwardKinematics(ik->elbow_up.theta1, ik->elbow_up.theta2);
        const auto down = arm.forwardKinematics(ik->elbow_down.theta1, ik->elbow_down.theta2);
        expectNear(up.x, target.x, 1e-8, "IK elbow-up verification X");
        expectNear(up.y, target.y, 1e-8, "IK elbow-up verification Y");
        expectNear(down.x, target.x, 1e-8, "IK elbow-down verification X");
        expectNear(down.y, target.y, 1e-8, "IK elbow-down verification Y");
    }

    bool invalid_link_rejected = false;
    try {
        [[maybe_unused]] const TwoLinkArm invalid{0.0, 1.0};
    } catch (const std::invalid_argument&) {
        invalid_link_rejected = true;
    }
    expectTrue(invalid_link_rejected, "Reject invalid link length");

    if (failures == 0) {
        std::cout << "\nAll tests passed.\n";
        return 0;
    }

    std::cerr << "\n" << failures << " test(s) failed.\n";
    return 1;
}
