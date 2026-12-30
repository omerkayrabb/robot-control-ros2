/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2
Summary: Dependency-free kinematics interfaces; all coordinates use metres/radians.
*/
#pragma once
#include "keeperbot/parameters.hpp"
namespace keeperbot {
using Vector3 = std::array<double, kSpace>;
using Joints = std::array<double, kDof>;
using Matrix3 = std::array<Vector3, kSpace>;
using Matrix6 = std::array<Joints, kDof>;
// Rotation columns are child axes expressed in parent coordinates.
struct Pose {
    Matrix3 rotation{};
    Vector3 position{};
};
struct Chain {
    Pose hand{};
    std::array<Vector3, kDof> origins{};
    std::array<Vector3, kDof> axes{};
};
struct IkResult {
    Joints joints{};
    double position_error{};
    double rotation_error{};
    bool converged = false;
};
Vector3 add(const Vector3 & left, const Vector3 & right);
Vector3 subtract(const Vector3 & left, const Vector3 & right);
Vector3 scale(const Vector3 & vector, double factor);
double norm(const Vector3 & vector);
Vector3 cross(const Vector3 & left, const Vector3 & right);
Vector3 rotate(const Matrix3 & rotation, const Vector3 & vector);
Matrix3 transpose(const Matrix3 & matrix);
Matrix3 multiply(const Matrix3 & left, const Matrix3 & right);
Pose compose(const Pose & left, const Pose & right);
Pose identity();
Pose dh_transform(std::size_t index, double angle);
Chain forward(const Joints & joints);
Matrix6 jacobian(const Chain & chain);
Vector3 rotation_error(const Matrix3 & desired, const Matrix3 & actual);
bool solve_linear(Matrix6 matrix, Joints right, Joints & solution);
Pose blocking_pose(const Vector3 & position);
IkResult inverse(const Pose & target, const Joints & seed);
bool finite_joints(const Joints & joints);
bool clearance_screen(const Joints & joints);
bool path_screen(const Joints & start, const Joints & finish);
double travel_time(const Joints & start, const Joints & finish);
}  // namespace keeperbot
