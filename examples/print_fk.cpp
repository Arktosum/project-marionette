#include <array>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "robots/arm5dof.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

void printConfiguration(const rsim::Robot& arm,
                        const std::string& label,
                        const std::vector<double>& q) {
    std::cout << "=== " << label << " ===\n";
    std::cout << "q = [";
    for (std::size_t i = 0; i < q.size(); ++i) {
        if (i > 0) {
            std::cout << ", ";
        }
        std::cout << std::fixed << std::setprecision(4) << q[i];
    }
    std::cout << "] rad\n";

    const auto poses = arm.forwardKinematics(q);
    const auto& links = arm.links();

    std::cout << "Links:\n";
    for (std::size_t i = 0; i < links.size(); ++i) {
        const rsim::Vec3& p = poses[i].p;
        std::cout << "  " << std::left << std::setw(8) << links[i].name
                  << std::right << " pos = ("
                  << std::setw(8) << std::fixed << std::setprecision(4) << p.x << ", "
                  << std::setw(8) << std::fixed << std::setprecision(4) << p.y << ", "
                  << std::setw(8) << std::fixed << std::setprecision(4) << p.z << ")\n";
    }

    const std::array<double, 16> m = poses.back().toMatrix4();
    std::cout << "End-effector 4x4:\n";
    for (std::size_t r = 0; r < 4; ++r) {
        std::cout << "  [";
        for (std::size_t c = 0; c < 4; ++c) {
            std::cout << std::setw(9) << std::fixed << std::setprecision(4) << m[r * 4 + c];
            if (c < 3) {
                std::cout << " ";
            }
        }
        std::cout << " ]\n";
    }
    std::cout << "\n";
}

}  // namespace

int main() {
    const rsim::Robot arm = rsim::makeArm5Dof(0.1, 0.3, 0.25, 0.1, 0.05);

    printConfiguration(arm, "Config 1: Zero configuration", {0.0, 0.0, 0.0, 0.0, 0.0});
    printConfiguration(arm, "Config 2: Base yaw +90 deg", {kPi / 2.0, 0.0, 0.0, 0.0, 0.0});
    printConfiguration(
        arm,
        "Config 3: Shoulder +90 deg, wrist pitch -90 deg, wrist roll +45 deg",
        {0.0, kPi / 2.0, 0.0, -kPi / 2.0, kPi / 4.0});

    return 0;
}
