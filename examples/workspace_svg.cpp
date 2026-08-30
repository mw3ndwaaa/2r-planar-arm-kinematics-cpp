#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

#include "robotics/kinematics/TwoLinkArm.hpp"

namespace {
constexpr double kPi = 3.14159265358979323846;

int mapX(double x, double scale, int center) {
    return static_cast<int>(center + x * scale);
}

int mapY(double y, double scale, int center) {
    return static_cast<int>(center - y * scale);
}
}  // namespace

int main() {
    using robotics::kinematics::TwoLinkArm;

    const TwoLinkArm arm{0.50, 0.35};
    constexpr int size = 800;
    constexpr int center = size / 2;
    const double scale = (size * 0.44) / arm.maxReach();

    std::ofstream svg{"workspace.svg"};
    if (!svg) {
        std::cerr << "Could not create workspace.svg\n";
        return 1;
    }

    svg << "<svg xmlns='http://www.w3.org/2000/svg' width='" << size
        << "' height='" << size << "' viewBox='0 0 " << size << ' ' << size << "'>\n";
    svg << "<rect width='100%' height='100%' fill='white'/>\n";
    svg << "<line x1='40' y1='" << center << "' x2='760' y2='" << center
        << "' stroke='black' stroke-width='1'/>\n";
    svg << "<line x1='" << center << "' y1='40' x2='" << center
        << "' y2='760' stroke='black' stroke-width='1'/>\n";

    // Sample the joint space and plot all reachable end-effector positions.
    for (int theta1_deg = -180; theta1_deg <= 180; theta1_deg += 4) {
        for (int theta2_deg = -180; theta2_deg <= 180; theta2_deg += 4) {
            const double theta1 = theta1_deg * kPi / 180.0;
            const double theta2 = theta2_deg * kPi / 180.0;
            const auto p = arm.forwardKinematics(theta1, theta2);
            svg << "<circle cx='" << mapX(p.x, scale, center)
                << "' cy='" << mapY(p.y, scale, center)
                << "' r='1.1' fill='#2d6cdf' fill-opacity='0.22'/>\n";
        }
    }

    svg << "<circle cx='" << center << "' cy='" << center
        << "' r='5' fill='black'/>\n";
    svg << "<text x='20' y='30' font-family='sans-serif' font-size='20'>"
        << "Two-Link Arm Reachable Workspace</text>\n";
    svg << "<text x='20' y='55' font-family='sans-serif' font-size='14'>"
        << "L1 = 0.50 m, L2 = 0.35 m</text>\n";
    svg << "</svg>\n";

    std::cout << "Created workspace.svg\n";
    return 0;
}
