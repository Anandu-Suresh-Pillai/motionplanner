#ifndef IK_HPP
#define IK_HPP

#include<eigen3/Eigen/Dense>
#include<math_utilities.hpp>
#include<config_reader.hpp>



/**
 * @file ur5e_ik.h
 * @brief Public interface for closed-form analytical inverse kinematics
 *        of the UR5e robotic arm. Implementation lives in ur5e_ik.cpp.
 */

/**
 * @brief Analytical inverse kinematics for a UR5e-family 6-DOF robotic arm.
 *
 * Computes all (up to) 8 analytical joint-angle solutions for a given
 * end-effector position and orientation, using the closed-form UR5e IK
 * derivation (based on the standard Denavit-Hartenberg parameters for
 * the UR5e). The 8 solutions correspond to the combinations of:
 *   - shoulder left / shoulder right   (theta1, 2 options)
 *   - wrist up / wrist down            (theta5, 2 options)
 *   - elbow up / elbow down            (theta3, 2 options)
 *
 * Solutions that fall outside the arm's reachable workspace, or that
 * fall on a wrist singularity (theta5 ~= 0 or pi), are flagged with
 * NaN values so callers can filter them out.
 *
 * @param pose   Desired end-effector position (x, y, z) in the robot base frame [m].
 * @param rot    Desired end-effector orientation as a 3x3 rotation matrix,
 *               expressed in the robot base frame. Column 0 = end-effector
 *               x-axis, column 1 = y-axis, column 2 = z-axis / approach vector.
 * @param config Robot parameters supplying DH link lengths, offsets, and singularity thresholds.
 *
 * @return An 8x6 matrix where each row is one candidate joint solution
 *         [theta1, theta2, theta3, theta4, theta5, theta6] in radians.
 *         Rows corresponding to unreachable or singular configurations
 *         are filled with NaN (check with Eigen's .isNaN() before use).
 *
 * @note DH link parameters (d1, a2, a3, d4, d5, d6) come from the
 *       RobotConfig; the defaults match the UR5e values:
 *       d1 = 0.1625 m, a2 = -0.425 m, a3 = -0.3922 m,
 *       d4 = 0.1333 m, d5 = 0.0997 m, d6 = 0.0996 m.
 *
 * @warning This function does not throw or assert on unreachable poses;
 *          it silently encodes failure as NaN in the corresponding row(s).
 *          Callers MUST check for NaN before using any returned solution.
 */
Eigen::Matrix<double,4,6> solUR5ik(const Eigen::Vector3d &pose, const Eigen::Matrix3d &rot,
const Config &config);

Eigen::Matrix<double,1,6> elbow_up_solution(const Eigen::Vector3d &pose, const Eigen::Matrix3d &rot,
const Config &config);

Eigen::Matrix<double,1,6> select_closest_elbow_up_solution(const Eigen::Vector3d &pose, const Eigen::Matrix3d &rot, Eigen::Matrix<double,1,6> & initial_joint_angles,
const Config &config);

bool is_selected_ik_valid(const Eigen::Matrix<double,1,6> &solution);

bool is_near_singularity(const Eigen::Matrix<double,1,6> &solution, Config &config);

#endif // IK_H