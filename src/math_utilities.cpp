#include<eigen3/Eigen/Dense>
#include<vector>
#include<cmath>
#include<math.h>
#include<algorithm>
#include<math_utilities.hpp>


Eigen::Matrix4d tcp_pose_to_transformation_matrix(const std::vector<double> &tcp){


    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();

    double rotation_angle = sqrt(pow(tcp[3],2) + pow(tcp[4],2) + pow(tcp[5],2));

    Eigen::Matrix3d skew_symmetric_mat = Eigen::Matrix3d::Zero();

    skew_symmetric_mat(0,1) = -1*tcp[5];
    skew_symmetric_mat(1,0) =  tcp[5];
    skew_symmetric_mat(2,0) = -1*tcp[4];
    skew_symmetric_mat(2,1) = tcp[3];
    skew_symmetric_mat(1,2) = -1*tcp[3];
    skew_symmetric_mat(0,2) = tcp[4];


    Eigen::Matrix3d rot = Eigen::Matrix3d::Identity();

    if(rotation_angle>1e-3){


        rot = rot + (sin(rotation_angle)/rotation_angle)*skew_symmetric_mat

    + ((1-cos(rotation_angle))/(pow(rotation_angle,2)))* skew_symmetric_mat*skew_symmetric_mat;


    }

    T.block<3,3>(0,0) = rot;

    T(0,3) = tcp[0];
    T(1,3) = tcp[1];
    T(2,3) = tcp[2];

    return T;
}

Eigen::Matrix<double,1,6> vectortoeigen(const std::vector<double> a){

    return Eigen::Map<Eigen::Matrix<double,1,6>>(a.begin(),a.end());
}

bool is_within_joint_limits(const Eigen::Matrix<double,1,6> &joint_angles , double upper_limit , double lower_limit){

    for (int i = 0; i<joint_angles.size();i++){

        if(joint_angles(i)>upper_limit || joint_angles(i)<lower_limit){

            return false;
        }
    }

    return true;
}


double angular_offset_l1(Eigen::Matrix<double,1,6> &current, Eigen::Matrix<double,1,6> &target){

    double sum = 0.0;

    for (int i =0; i<current.size();i++){

        double difference  = std::fmod(std::abs(current(i) - target(i)),2*M_PI);

        double offset = std::min(difference, 2*M_PI - difference);

        sum+=offset;
    }

    return sum;
}

double angular_offset_l2(Eigen::Matrix<double,1,6> &current, Eigen::Matrix<double,1,6> &target){

    double sum = 0.0;

    for (int i =0; i<current.size();i++){

        double difference  = std::fmod(std::abs(current(i) - target(i)),2*M_PI);

        double offset = std::min(difference, 2*M_PI - difference);

        sum+= offset*offset;
    }

    return sum;
}

void wrap_angles(Eigen::Matrix<double,1,6> &t){

    for(int i = 0 ; i < t.size() ; i++){

        t(i) = (std::remainder(t(i),2.0*M_PI));
    }
}