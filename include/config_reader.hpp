#ifndef CONFIG_READER_HPP
#define CONFIG_READER_HPP


#include<nlohmann/json.hpp>
#include<string>
#include<eigen3/Eigen/Dense>

class Config{

    public:

    //cpp intialises based on declaration order
    nlohmann::json  data_container;
    const double d1;
    const double a2;
    const double a3;
    const double d4;
    const double d5;
    const double d6;
    const double ik_wrist_singularity_threshold;
    const double ik_shoulder_singularity_threshold_m;
    const double ik_sine_singularity_threshold;
    const std::string robot_name;
    const std::string config_path;
    const double max_joint_velocity;
    const double max_joint_acceleration;
    const double upper_joint_limit;
    const double lower_joint_limit;
    const double lookahead_time;
    const double servo_gain;
    const double servo_execution_interval;
    const Eigen::Matrix<double,1,6> alpha_offset;
    const Eigen::Matrix<double,1,6> theta_offset;
    //const double servo_sampling_interval;

    
    auto read_from_json(const std::string &config_file_path ,const std::string &manipulator_name,
    const std::string &firstkey , const std::string &secondkey);

    std::vector<double> read_offsets(const std::string &manipulator_name,
    const std::string &firstkey,const std::string &secondkey);

    Config(const std::string &config_file_path , const std::string &manipulator_name);



};


#endif