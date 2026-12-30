#ifndef TURTLEBOT_STRIKER_TO_EULER_H
#define TURTLEBOT_STRIKER_TO_EULER_H

#include <cmath>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>


// Converts a quaternion into roll, pitch and yaw angles, returned as x, y and z of a point. The
// function lives in this header, so including the header is enough, there is nothing to add to
// CMakeLists.txt.
inline geometry_msgs::msg::Point ToEulerAngle(geometry_msgs::msg::Quaternion q) {

    geometry_msgs::msg::Point euler_angles;

    // roll (x-axis rotation)
    double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    euler_angles.x = std::atan2(sinr_cosp, cosr_cosp);

    // pitch (y-axis rotation)
    double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    if (std::fabs(sinp) >= 1.0)
        euler_angles.y = std::copysign(M_PI / 2.0, sinp);  // use 90 degrees if out of range
    else
        euler_angles.y = std::asin(sinp);

    // yaw (z-axis rotation)
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    euler_angles.z = std::atan2(siny_cosp, cosy_cosp);

    return euler_angles;
}


#endif  // TURTLEBOT_STRIKER_TO_EULER_H
