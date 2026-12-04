#include<eigen3/Eigen/Dense>
#include<vector>


Eigen::Matrix4d tcp_pose_to_transformation_matrix(const std::vector<double> &tcp);

bool is_within_joint_limits(const Eigen::Matrix<double,1,6> &joint_angles , double upper_limit , double lower_limit);

double angular_offset_l1(Eigen::Matrix<double,1,6> &current, Eigen::Matrix<double,1,6> &target);

double angular_offset_l2(Eigen::Matrix<double,1,6> &current, Eigen::Matrix<double,1,6> &target);

void wrap_angles(Eigen::Matrix<double,1,6> &t);

Eigen::Matrix<double,1,6> vectortoeigen(std::vector<double> &a);