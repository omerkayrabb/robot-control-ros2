/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Project: EE451 Project 2 - UR5e goalkeeper
Summary: Implementation of kinematics; see its matching header and report.
*/
#include "keeperbot/kinematics.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace keeperbot {
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Add two Cartesian vectors componentwise.
Input: Two three-component vectors.
Output: Their vector sum.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Vector3 add(const Vector3 & left, const Vector3 & right) {
    Vector3 result{};
    for (std::size_t axis = 0; axis < kSpace; ++axis) {
        result[axis] = left[axis] + right[axis];
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Subtract Cartesian vectors.
Input: Minuend and subtrahend vectors.
Output: Difference vector.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Vector3 subtract(const Vector3 & left, const Vector3 & right) {
    return add(left, scale(right, -kOne));
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Scale a Cartesian vector.
Input: Vector and scalar multiplier.
Output: Scaled vector.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Vector3 scale(const Vector3 & vector, double factor) {
    Vector3 result{};
    for (std::size_t axis = 0; axis < kSpace; ++axis) {
        result[axis] = factor * vector[axis];
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Compute a Euclidean vector length.
Input: Three-component vector.
Output: Nonnegative magnitude.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
double norm(const Vector3 & vector) {
    double sum = kZero;
    for (double value : vector) {
        sum += value * value;
    }
    return std::sqrt(sum);
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Compute the right-handed cross product.
Input: Two vectors in the same frame.
Output: Their cross product.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Vector3 cross(const Vector3 & left, const Vector3 & right) {
    return {left[1] * right[2] - left[2] * right[1],
            left[2] * right[0] - left[0] * right[2],
            left[0] * right[1] - left[1] * right[0]};
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Express a vector through a rotation matrix.
Input: Rotation and child-frame vector.
Output: Parent-frame vector.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Vector3 rotate(const Matrix3 & rotation, const Vector3 & vector) {
    Vector3 result{};
    for (std::size_t row = 0; row < kSpace; ++row) {
        for (std::size_t column = 0; column < kSpace; ++column) {
            result[row] += rotation[row][column] * vector[column];
        }
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Transpose a three-dimensional matrix.
Input: Input matrix.
Output: Transposed matrix; inverse for a rotation.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Matrix3 transpose(const Matrix3 & matrix) {
    Matrix3 result{};
    for (std::size_t row = 0; row < kSpace; ++row) {
        for (std::size_t column = 0; column < kSpace; ++column) {
            result[row][column] = matrix[column][row];
        }
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Multiply two rotation matrices.
Input: Left and right matrices in composition order.
Output: Matrix product.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Matrix3 multiply(const Matrix3 & left, const Matrix3 & right) {
    Matrix3 result{};
    for (std::size_t row = 0; row < kSpace; ++row) {
        for (std::size_t column = 0; column < kSpace; ++column) {
            for (std::size_t inner = 0; inner < kSpace; ++inner) {
                result[row][column] += left[row][inner] * right[inner][column];
            }
        }
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Compose rigid transformations using column vectors.
Input: Parent-to-intermediate and intermediate-to-child poses.
Output: Parent-to-child pose.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Pose compose(const Pose & left, const Pose & right) {
    return {multiply(left.rotation, right.rotation), add(left.position, rotate(left.rotation, right.position))};
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Construct a zero-translation identity pose.
Input: None.
Output: Identity rotation and zero position.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Pose identity() {
    Pose result{};
    for (std::size_t axis = 0; axis < kSpace; ++axis) {
        result.rotation[axis][axis] = kOne;
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Construct one classical DH transform.
Input: Zero-based joint index and its angle in radians.
Output: Transform from the preceding DH frame.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Pose dh_transform(std::size_t index, double angle) {
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    const double twist_cosine = std::cos(kAlpha[index]);
    const double twist_sine = std::sin(kAlpha[index]);
    Pose result{};
    result.rotation = {{{cosine, -sine * twist_cosine, sine * twist_sine},
                        {sine, cosine * twist_cosine, -cosine * twist_sine},
                        {kZero, twist_sine, twist_cosine}}};
    result.position = {kA[index] * cosine, kA[index] * sine, kD[index]};
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Evaluate the world-to-palm transform and joint axes.
Input: Six commanded/measured joint angles.
Output: Palm pose, joint origins and axes in world coordinates.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Chain forward(const Joints & joints) {
    Chain result{};
    Pose transform = identity();
    // Gazebo spawns base_link at x=4; its internal DH base is rotated by pi.
    transform.position[0] = kBaseX;
    transform.rotation[0][0] = -kOne;
    transform.rotation[1][1] = -kOne;
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        result.origins[joint] = transform.position;
        for (std::size_t axis = 0; axis < kSpace; ++axis) {
            result.axes[joint][axis] = transform.rotation[axis][2];
        }
        transform = compose(transform, dh_transform(joint, joints[joint]));
    }
    // The palm centre, rather than the flange, is the controlled tool point.
    Pose glove = identity();
    glove.rotation[0][0] = -kOne;
    glove.rotation[1][1] = -kOne;
    glove.position[2] = kGloveOffset;
    result.hand = compose(transform, glove);
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Construct the geometric palm Jacobian.
Input: Forward-chain geometry.
Output: Six-by-six matrix mapping joint rates to world twist.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Matrix6 jacobian(const Chain & chain) {
    Matrix6 result{};
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        const Vector3 linear = cross(chain.axes[joint], subtract(chain.hand.position, chain.origins[joint]));
        for (std::size_t axis = 0; axis < kSpace; ++axis) {
            result[axis][joint] = linear[axis];
            result[axis + kSpace][joint] = chain.axes[joint][axis];
        }
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Compute a world-frame rotation logarithm.
Input: Desired and measured proper rotation matrices.
Output: Axis-angle error vector in radians.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Vector3 rotation_error(const Matrix3 & desired, const Matrix3 & actual) {
    const Matrix3 relative = multiply(desired, transpose(actual));
    const double cosine = std::clamp((relative[0][0] + relative[1][1] + relative[2][2] - kOne) * kHalf, -kOne, kOne);
    const double angle = std::acos(cosine);
    const Vector3 skew{{relative[2][1] - relative[1][2], relative[0][2] - relative[2][0], relative[1][0] - relative[0][1]}};
    Vector3 result{};
    if (angle < kSmallAngle) {
        result = scale(skew, kHalf);
    } else if (kPi - angle < kSmallAngle) {
        // Near pi, select the largest diagonal to avoid division by sin(pi).
        std::size_t largest = 0;
        for (std::size_t axis = 1; axis < kSpace; ++axis) {
            if (relative[axis][axis] > relative[largest][largest]) {
                largest = axis;
            }
        }
        Vector3 direction{};
        direction[largest] = std::sqrt(std::max(kZero, (relative[largest][largest] + kOne) * kHalf));
        for (std::size_t axis = 0; axis < kSpace; ++axis) {
            if (axis != largest) {
                direction[axis] = (relative[axis][largest] + relative[largest][axis]) / (kTwo * kTwo * direction[largest]);
            }
        }
        result = scale(direction, angle);
    } else {
        result = scale(skew, angle / (kTwo * std::sin(angle)));
    }
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Solve a damped six-dimensional linear system with pivoting.
Input: Matrix and right-hand side by value; output reference.
Output: Success flag and solution vector.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
bool solve_linear(Matrix6 matrix, Joints right, Joints & solution) {
    bool valid = true;
    // Partial-pivot Gauss-Jordan elimination; failure is propagated, never hidden.
    for (std::size_t pivot = 0; pivot < kDof && valid; ++pivot) {
        std::size_t best = pivot;
        for (std::size_t row = pivot + 1; row < kDof; ++row) {
            if (std::abs(matrix[row][pivot]) > std::abs(matrix[best][pivot])) {
                best = row;
            }
        }
        valid = std::abs(matrix[best][pivot]) > kEpsilon;
        if (valid) {
            std::swap(matrix[pivot], matrix[best]);
            std::swap(right[pivot], right[best]);
            const double divisor = matrix[pivot][pivot];
            for (std::size_t column = pivot; column < kDof; ++column) {
                matrix[pivot][column] /= divisor;
            }
            right[pivot] /= divisor;
            for (std::size_t row = 0; row < kDof; ++row) {
                if (row != pivot) {
                    const double factor = matrix[row][pivot];
                    for (std::size_t column = pivot; column < kDof; ++column) {
                        matrix[row][column] -= factor * matrix[pivot][column];
                    }
                    right[row] -= factor * right[pivot];
                }
            }
        }
    }
    solution = right;
    return valid;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Set palm orientation toward the incoming ball.
Input: Desired world palm centre.
Output: Full world pose with fingers pointing down.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
Pose blocking_pose(const Vector3 & position) {
    // Fingers point down, palm normal faces the incoming ball (-world X).
    return {{{{kZero, kZero, -kOne}, {kZero, -kOne, kZero}, {-kOne, kZero, kZero}}}, position};
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Validate finiteness and the supplied URDF joint limits.
Input: Six joint angles.
Output: True only if every joint is finite and within bounds.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
bool finite_joints(const Joints & joints) {
    bool valid = true;
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        valid = valid && std::isfinite(joints[joint]) && joints[joint] >= kLower[joint] && joints[joint] <= kUpper[joint];
    }
    return valid;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Iteratively solve full-pose inverse kinematics.
Input: Desired world palm pose and seed joints.
Output: Candidate joints, measured residuals and convergence flag.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
IkResult inverse(const Pose & target, const Joints & seed) {
    IkResult result{};
    result.joints = seed;
    bool active = finite_joints(seed);
    for (int iteration = 0; iteration < kIkIterations && active; ++iteration) {
        const Chain chain = forward(result.joints);
        const Vector3 linear = subtract(target.position, chain.hand.position);
        const Vector3 angular = rotation_error(target.rotation, chain.hand.rotation);
        result.position_error = norm(linear);
        result.rotation_error = norm(angular);
        result.converged = result.position_error <= kPositionTolerance && result.rotation_error <= kRotationTolerance;
        active = !result.converged;
        if (active) {
            Matrix6 weighted = jacobian(chain);
            Joints error{};
            for (std::size_t axis = 0; axis < kSpace; ++axis) {
                error[axis] = linear[axis];
                error[axis + kSpace] = kOrientationWeight * angular[axis];
                for (std::size_t joint = 0; joint < kDof; ++joint) {
                    weighted[axis + kSpace][joint] *= kOrientationWeight;
                }
            }
            Matrix6 normal{};
            for (std::size_t row = 0; row < kDof; ++row) {
                for (std::size_t column = 0; column < kDof; ++column) {
                    for (std::size_t inner = 0; inner < kDof; ++inner) {
                        normal[row][column] += weighted[row][inner] * weighted[column][inner];
                    }
                }
                normal[row][row] += kDamping * kDamping;
            }
            Joints intermediate{};
            active = solve_linear(normal, error, intermediate);
            Joints step{};
            double largest = kZero;
            for (std::size_t joint = 0; joint < kDof; ++joint) {
                for (std::size_t row = 0; row < kDof; ++row) {
                    step[joint] += weighted[row][joint] * intermediate[row];
                }
                largest = std::max(largest, std::abs(step[joint]));
            }
            double fraction = largest > kMaxIkStep ? kMaxIkStep / largest : kOne;
            const double old_cost = result.position_error * result.position_error + kOrientationWeight * kOrientationWeight * result.rotation_error * result.rotation_error;
            bool accepted = false;
            for (int trial = 0; trial < kLineSearchSteps && !accepted && active; ++trial) {
                Joints candidate{};
                for (std::size_t joint = 0; joint < kDof; ++joint) {
                    candidate[joint] = std::clamp(result.joints[joint] + fraction * step[joint], kLower[joint], kUpper[joint]);
                }
                const Pose pose = forward(candidate).hand;
                const double position_error = norm(subtract(target.position, pose.position));
                const double angle_error = norm(rotation_error(target.rotation, pose.rotation));
                const double cost = position_error * position_error + kOrientationWeight * kOrientationWeight * angle_error * angle_error;
                accepted = cost < old_cost;
                if (accepted) {
                    result.joints = candidate;
                }
                fraction *= kHalf;
            }
            active = active && accepted;
        }
    }
    const Pose achieved = forward(result.joints).hand;
    result.position_error = norm(subtract(target.position, achieved.position));
    result.rotation_error = norm(rotation_error(target.rotation, achieved.rotation));
    result.converged = finite_joints(result.joints) && result.position_error <= kPositionTolerance && result.rotation_error <= kRotationTolerance;
    return result;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Perform coarse joint-origin and glove ground checks.
Input: Candidate joint configuration.
Output: Whether simplified clearance bounds are satisfied.
Additional info: Simulation-only; no mesh collision guarantee.
*/
bool clearance_screen(const Joints & joints) {
    const Chain chain = forward(joints);
    bool valid = finite_joints(joints);
    // Conservative ground checks only. This is NOT a mesh collision checker.
    for (std::size_t joint = 2; joint < kDof; ++joint) {
        valid = valid && chain.origins[joint][2] >= kLinkClearance;
    }
    const Vector3 tip{{kGloveTip, kZero, kZero}};
    const Vector3 tip_world = add(chain.hand.position, rotate(chain.hand.rotation, tip));
    const double palm_extent = kPalmHalfLength * std::abs(chain.hand.rotation[2][0]) + kPalmHalfWidth * std::abs(chain.hand.rotation[2][1]) + kPalmHalfThickness * std::abs(chain.hand.rotation[2][2]);
    valid = valid && tip_world[2] >= kGroundClearance && chain.hand.position[2] - palm_extent >= kGroundClearance;
    return valid;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Sample ground clearance along a joint interpolation.
Input: Measured start and candidate target joints.
Output: True if every sampled configuration passes the screen.
Additional info: Simulation-only; no mesh collision guarantee.
*/
bool path_screen(const Joints & start, const Joints & finish) {
    bool valid = true;
    for (std::size_t sample = 0; sample <= kPathSamples && valid; ++sample) {
        Joints intermediate{};
        const double fraction = static_cast<double>(sample) / static_cast<double>(kPathSamples);
        for (std::size_t joint = 0; joint < kDof; ++joint) {
            intermediate[joint] = start[joint] + fraction * (finish[joint] - start[joint]);
        }
        valid = clearance_screen(intermediate);
    }
    return valid;
}
/*
Date: 2026-11-08
Developed by: Omer Kayra Bekar
Summary: Estimate a rest-to-rest motion duration.
Input: Starting and target joint angles.
Output: Trapezoidal-profile estimate plus settling allowance.
Additional info: All model dimensions and tuning constants are declared in headers.
*/
double travel_time(const Joints & start, const Joints & finish) {
    double longest = kZero;
    for (std::size_t joint = 0; joint < kDof; ++joint) {
        longest = std::max(longest, std::abs(finish[joint] - start[joint]));
    }
    // Conservative rest-to-rest trapezoid estimate, plus a settling allowance.
    const double ramp_distance = kJointSpeed * kJointSpeed / kJointAcceleration;
    const double duration = longest <= ramp_distance ? kTwo * std::sqrt(longest / kJointAcceleration) : longest / kJointSpeed + kJointSpeed / kJointAcceleration;
    return duration + kMotionSettlingTime;
}
}  // namespace keeperbot
