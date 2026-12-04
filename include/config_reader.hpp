#ifndef CONFIG_READER_HPP
#define CONFIG_READER_HPP


#include<nlohmann/json.hpp>
#include<string>
#include<eigen3/Eigen/Dense>

class Config{

    public:

    //cpp intialises based on declaration order
    nlohmann::json  data_container;
    double d1;
    double a2;
    double a3;
    double d4;
    double d5;
    double d6;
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
    const std::vector<double> alpha_offset;
    const std::vector<double> theta_offset;
    double d1_offset = 0;
    double a2_offset = 0;
    double a3_offset = 0;
    double d4_offset = 0;
    double d5_offset = 0;
    double d6_offset = 0;
    bool enable_calibration = false;
    //const double servo_sampling_interval;

    
    auto read_from_json(const std::string &config_file_path ,const std::string &manipulator_name,
    const std::string &firstkey , const std::string &secondkey);

    std::vector<double> read_offsets(const std::string &manipulator_name,
    const std::string &firstkey,const std::string &secondkey);


    void modify_params();

    Config(const std::string &config_file_path , const std::string &manipulator_name);



};


#endif