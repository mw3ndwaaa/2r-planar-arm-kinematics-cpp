#include <cmath>
#include <iomanip>
#include <iostream>

#include "robotics/kinematics/TwoLinkArm.hpp"

namespace {
constexpr double kPi = 3.14159265358979323846;

double degreesToRadians(double degrees) {
    return degrees * kPi / 180.0;
}

double radiansToDegrees(double radians) {
    return radians * 180.0 / kPi;
}
}  // namespace

int main() {
    using robotics::geometry::Vector2D;
    using robotics::kinematics::TwoLinkArm;

    std::cout << "Two-Link Planar Robot Arm Demo\n"
              << "--------------------------------\n";

    double l1 = 0.50;
    double l2 = 0.35;
    double theta1_deg = 30.0;
    double theta2_deg = 45.0;

    std::cout << "Link 1 length [m] (default 0.50): ";
    if (!(std::cin >> l1)) return 1;
    std::cout << "Link 2 length [m] (default 0.35): ";
    if (!(std::cin >> l2)) return 1;

    try {
        TwoLinkArm arm{l1, l2};

        std::cout << "Joint 1 angle [deg]: ";
        if (!(std::cin >> theta1_deg)) return 1;
        std::cout << "Joint 2 angle [deg]: ";
        if (!(std::cin >> theta2_deg)) return 1;

        const auto end_effector = arm.forwardKinematics(
            degreesToRadians(theta1_deg),
            degreesToRadians(theta2_deg));

        std::cout << std::fixed << std::setprecision(4)
                  << "\nForward kinematics\n"
                  << "End-effector X: " << end_effector.x << " m\n"
                  << "End-effector Y: " << end_effector.y << " m\n";

        Vector2D target{};
        std::cout << "\nTarget X for inverse kinematics [m]: ";
        if (!(std::cin >> target.x)) return 1;
        std::cout << "Target Y for inverse kinematics [m]: ";
        if (!(std::cin >> target.y)) return 1;

        const auto solutions = arm.inverseKinematics(target);
        if (!solutions) {
            std::cout << "Target is outside the robot workspace.\n";
            return 0;
        }

        std::cout << "\nInverse kinematics solutions\n"
                  << "Elbow-up:   theta1 = "
                  << radiansToDegrees(solutions->elbow_up.theta1)
                  << " deg, theta2 = "
                  << radiansToDegrees(solutions->elbow_up.theta2) << " deg\n"
                  << "Elbow-down: theta1 = "
                  << radiansToDegrees(solutions->elbow_down.theta1)
                  << " deg, theta2 = "
                  << radiansToDegrees(solutions->elbow_down.theta2) << " deg\n";

    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }

    return 0;
}
