/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Implementation of main; see its matching header and report.
*/
#include "keeperbot/main.hpp"
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Run the executable entry point.
Input: Process arguments if present.
Output: Process success/failure status.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    int result = keeperbot::kSuccessExit;
    try {
        rclcpp::spin(std::make_shared<keeperbot::KeeperNode>());
    } catch (const std::exception & error) {
        RCLCPP_ERROR(rclcpp::get_logger(keeperbot::kNodeName), keeperbot::kErrorFormat, error.what());
        result = keeperbot::kFailureExit;
    }
    rclcpp::shutdown();
    return result;
}
