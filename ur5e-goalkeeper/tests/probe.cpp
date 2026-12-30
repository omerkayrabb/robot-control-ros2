/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Implementation of probe; see its matching header and report.
*/
#include "probe.hpp"
#include <iostream>
#include <iomanip>
namespace keeperbot {
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Stream full-pose FK for independent XML comparison.
Input: Rows of six joint angles on standard input.
Output: Rotation and position rows on standard output.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
int run_probe() {
    Joints joints{};
    bool reading = true;
    std::cout << std::setprecision(kProbePrecision);
    while (reading) {
        for (double & joint : joints) {
            reading = reading && static_cast<bool>(std::cin >> joint);
        }
        if (reading) {
            const Pose result = forward(joints).hand;
            for (const auto & row : result.rotation) {
                for (double value : row) {
                    std::cout << value << kProbeSpace;
                }
            }
            for (double value : result.position) {
                std::cout << value << kProbeSpace;
            }
            std::cout << kProbeNewline;
        }
    }
    return kSuccessExit;
}
}
