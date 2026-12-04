
#include <cmath>
#include <limits>
#include<iostream>
#include<eigen3/Eigen/Dense>
#include<math_utilities.hpp>
#include<config_reader.hpp>
#include<ik.hpp>

/**
 * @file ik.cpp
 * @brief Closed-form analytical inverse kinematics for the UR5e robotic arm.
 */

/**
 * @brief Implementation of analytical inverse kinematics for UR5e.
 *
 * Computes all (up to) 8 analytical joint-angle solutions for a given
 * end-effector position and orientation, using the closed-form UR5e IK
 * derivation.
 * See ur5e_ik.h for complete parameter and return value specifications.
 */

Eigen::Matrix<double,4,6> solUR5ik(const Eigen::Vector3d &pose, const Eigen::Matrix3d &rot,
                                    const Config &config){
    const double d1 = config.d1;
    const double a2 = config.a2;
    const double a3 = config.a3;
    const double d4 = config.d4;
    const double d5 = config.d5;
    const double d6 = config.d6;
    const double wristSingularityThreshold = config.ik_wrist_singularity_threshold;

    /// Output buffer: 4 candidate joint solutions, 6 joints each. only picking elbow up
    Eigen::Matrix<double,4,6> ur5e_ik;

    ur5e_ik.setConstant(std::numeric_limits<double>::quiet_NaN()); //intialising to nan


    Eigen::Vector3d p = pose; ///< Local copy of the target position.
    Eigen::Matrix3d r = rot;  ///< Local copy of the target orientation.

    /**
     * @brief Wrist center x/y position.
     *
     * Computed by subtracting the tool-flange offset (d6) along the
     * end-effector approach vector (column 2 of the rotation matrix)
     * from the target position. This reduces the problem to solving
     * theta1 from the position of the wrist center rather than the
     * tool tip.
     */
    double x5 = p(0) - d6*r(0,2);
    double y5 = p(1) - d6*r(1,2);

    /// Base angle component of theta1, from wrist-center x/y.
    double t1_a = atan2(x5,-y5);

    /**
     * @brief Reachability guard: theta1 discriminant.
     *
     * disc1 = x5^2 + y5^2 - d4^2 must be non-negative for a real
     * solution to exist (it is the argument of a square root used
     * to form the offset angle between the wrist center and the
     * d4 shoulder-offset circle). If negative, the target x/y
     * position is unreachable given the d4 offset, and t1_b (and
     * therefore theta1) is set to NaN.
     */
    double disc1 = x5*x5 + y5*y5 - d4*d4;
    double t1_b = (disc1 < 0.0)
        ? std::numeric_limits<double>::quiet_NaN()
        : atan2(sqrt(disc1), d4);

    int k = 0; ///< Row index into the output matrix (0..7).

    /*
     * Outer loop: two solutions for theta1 (shoulder left/right).
     * sign1: -1 or +1, selects which branch of theta1 to compute.
     */
    for (int sign1 : {-1,1}){ //shoulder_angle

        /// Shoulder joint angle. NaN propagates automatically if disc1 < 0.
        double theta1 = t1_a + sign1*t1_b;

        double s1 = sin(theta1); ///< sin(theta1), cached for reuse.
        double c1 = cos(theta1); ///< cos(theta1), cached for reuse.

        /// cos(theta5), derived from the target orientation and theta1.
        double c5 = s1*r(0,2) - c1*r(1,2);

        /// Intermediate orientation term used later for theta_234_sum.
        double A = c1*r(0,0) + s1*r(1,0);

        double d = (s1*r(0,0) - c1*r(1,0)); ///< Intermediate term for |sin(theta5)|.
        double e = (s1*r(0,1) - c1*r(1,1)); ///< Intermediate term for |sin(theta5)|.

        /// Magnitude of sin(theta5); sign is chosen in the inner loop below.
        double s5_magnitude = sqrt((d*d) + (e*e));

        /*
         * Middle loop: two solutions for theta5 (wrist up/down).
         * sign: -1 or +1, selects the sign of sin(theta5).
         */
        for (int sign : {-1,1}){ //wrist_2 angle

            double s5 = sign*s5_magnitude; ///< Signed sin(theta5) for this branch.

            /// Wrist 2 joint angle.
            double theta5 = atan2(s5,c5);

            /**
             * @brief Reachability guard: wrist singularity.
             *
             * When s5 ~= 0 (theta5 near 0 or pi), theta6 is undefined
             * because the wrist axes become aligned (gimbal lock) and
             * infinitely many (theta4, theta6) combinations satisfy the
             * target orientation. Rather than dividing by ~0, theta6 is
             * flagged as NaN for this branch.
             */
            double theta6;
            if (fabs(s5) < wristSingularityThreshold) {
                theta6 = std::numeric_limits<double>::quiet_NaN();
            } else {
                theta6 = atan2(((c1*r(1,1) - s1*r(0,1))/s5) , ((s1*r(0,0) - c1*r(1,0))/s5));
            }

            double c6 = cos(theta6); ///< cos(theta6), cached for reuse.
            double s6 = sin(theta6); ///< sin(theta6), cached for reuse.

            /// Combined angle theta2 + theta3 + theta4, needed before
            /// they can be individually decomposed.
            double theta_234_sum = atan2(c5*c6*r(2,0) - s6*A , c5*c6*A + s6*r(2,0));

            double c234 = cos(theta_234_sum); ///< cos(theta2+theta3+theta4).
            double s234 = sin(theta_234_sum); ///< sin(theta2+theta3+theta4).

            /// Planar (in-plane) coordinates of the elbow point, used to
            /// solve the remaining 2-link planar sub-problem (theta2, theta3).
            double K_c = p(0)*c1 + p(1)*s1 + c234*s5*d6 - s234*d5;
            double K_s = p(2) - d1 + c234*d5 + s234*s5*d6;

            /// Law-of-cosines term for the elbow angle theta3.
            double c3 = (K_s*K_s + K_c*K_c - a2*a2 - a3*a3) / (2*a2*a3);

            /**
             * @brief Reachability guard: theta3 domain.
             *
             * |c3| must not exceed 1 for a real elbow solution to exist.
             * If it does, the target lies outside the reachable radius
             * of the upper arm / forearm linkage for this branch.
             */

            bool c3_valid = (fabs(c3) <= 1.0);

            /// Elbow up <=> s3 * K_c < 0 (a2*a3 > 0 for UR). Use the opposite sign for elbow down.
            const int sign2_up = (K_c > 0.0) ? -1 : 1;          // <-- (A) new line, just before the loop

            for (int sign2 : {sign2_up}) {                       // <-- (B) was: for (int sign2 : {1} )

                if (std::isnan(theta1) || std::isnan(theta6) || !c3_valid) {
                    ur5e_ik.row(k).setConstant(std::numeric_limits<double>::quiet_NaN());
                    k += 1;
                    continue;
                }

                double s3 = sign2 * sqrt(std::max(0.0, 1.0 - c3*c3));


                double theta3 = atan2(s3,c3); ///< Elbow joint angle.

                /// Shoulder-lift joint angle, from the 2-link planar geometry.
                double theta2 = atan2(K_s, K_c) - atan2(a3*s3, a3*c3 + a2);

                /// Wrist 1 joint angle, recovered from the combined sum.
                double theta4 = theta_234_sum - theta2 - theta3;

                ur5e_ik(k,0) = theta1;
                ur5e_ik(k,1) = theta2;
                ur5e_ik(k,2) = theta3;
                ur5e_ik(k,3) = theta4;
                ur5e_ik(k,4) = theta5;
                ur5e_ik(k,5) = theta6;


                if(config.enable_calibration){

                std::vector<double> offset = config.theta_offset;

                ur5e_ik.row(k) = ur5e_ik.row(k) - vectortoeigen(offset);


                }
                
                k += 1;
            }
        }
    }

    return ur5e_ik;
}


Eigen::Matrix<double,1,6> elbow_up_solution(const Eigen::Vector3d &pose, const Eigen::Matrix3d &rot, const Config &config){

    Eigen::Matrix<double,4,6> result = solUR5ik(pose, rot, config);


    for (int i =0; i<result.rows();i++){

        Eigen::Matrix<double,1,6> val = result.row(i);

        if(val.allFinite()){

         

         return val;

        }
    }

    

    return {};
    
}

Eigen::Matrix<double,1,6> select_closest_elbow_up_solution(const Eigen::Vector3d &pose, const Eigen::Matrix3d &rot, Eigen::Matrix<double,1,6> & initial_joint_angles, 
const Config &config){

    Eigen::Matrix<double,4,6> result = solUR5ik(pose, rot, config);
    std::cout << "IK candidates:\n" << result << "\n";

    double min = std::numeric_limits<double>::max();
    int min_index = -1;

    for(int i =0; i<result.rows();i++){

        Eigen::Matrix<double,1,6> target  = result.row(i);

        if(target.allFinite()){

            double val  = angular_offset_l2(initial_joint_angles,target);
                if(val<min){

                    wrap_angles(target);

                    if(is_within_joint_limits(target,config.upper_joint_limit,config.lower_joint_limit)){

                    min = val;
                    min_index = i;
                    result.row(i) = target;

                    }
                }
        }
    }

    if(min_index<0){

        std::cerr<<"NaN Error or Joint Limit Error";
        double k = std::numeric_limits<double>::quiet_NaN();
        return {k,k,k,k,k,k};
    }

    return result.row(min_index);
}

bool is_selected_ik_valid(const Eigen::Matrix<double,1,6> &solution){

    return solution.allFinite();
}

bool is_near_singularity(const Eigen::Matrix<double,1,6> &solution, Config &config){

    bool elbow = std::abs(std::sin(solution(2)))<config.ik_sine_singularity_threshold;

    bool shoulder = std::abs(config.a2*std::cos(solution(1)) + config.a3 * std::cos(solution(1) + solution(2)) +
                    config.d5 * std::sin(solution(1) + solution(2) + solution(3))) < config.ik_shoulder_singularity_threshold_m;

    bool wrist2 = std::abs(std::sin(solution(4))) < config.ik_wrist_singularity_threshold;


    if(elbow){

        std::cerr<<"\nElbow is near singularity";
        return true;
    }

    if(shoulder){

        std::cerr<<"\nShoulder is near singularity";
        return true;
    }

    if(wrist2){

        std::cerr<<"\nWrist_2 is near singularity";
        return true;
    }

    return false;

}