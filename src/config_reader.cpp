#include<fstream>
#include<nlohmann/json.hpp>
#include<string>
#include<iostream>
#include<config_reader.hpp>


    //need to rewrite this function. too many file openings
    auto Config::read_from_json(const std::string &config_file_path ,const std::string &manipulator_name,
    const std::string &firstkey , const std::string &secondkey){


        if(data_container.empty()){

        std::ifstream file (config_file_path);
        if(!file.is_open()){
            
            std::cerr<<"\nCannot open Config file ";
    
        }

        file >> data_container;

        }


        if(secondkey.empty()){
            
            return data_container[manipulator_name][firstkey];
        }
        
        return data_container[manipulator_name][firstkey][secondkey];
    }

    std::vector<double> Config::read_offsets(const std::string &manipulator_name,
    const std::string &firstkey,const std::string &secondkey){

        if(secondkey.empty()){
            
            return data_container[manipulator_name][firstkey].get<std::vector<double>>();
        }
        
        return data_container[manipulator_name][firstkey][secondkey].get<std::vector<double>>();
    }

    void Config::modify_params(){

        if(Config::enable_calibration){

            d1 = d1 + d1_offset;
            d4 = d4 + d4_offset;
            a2 = a2 + a2_offset;
            a3 = a3 + a3_offset;
            d5 = d5 + d5_offset;
            d6 = d6 + d6_offset;

            std::cout<<"\nUsing calibrated params";

        }

        else{

            std::cout<<"\nUsing nominal params";
        }

    }


    Config::Config(const std::string &config_file_path , const std::string &manipulator_name)
    :
    d1(read_from_json(config_file_path,manipulator_name,"DH_PARAMETERS","d1")),
    a2(read_from_json(config_file_path,manipulator_name,"DH_PARAMETERS","a2")),
    a3(read_from_json(config_file_path,manipulator_name,"DH_PARAMETERS","a3")),
    d4(read_from_json(config_file_path,manipulator_name,"DH_PARAMETERS","d4")),
    d5(read_from_json(config_file_path,manipulator_name,"DH_PARAMETERS","d5")),
    d6(read_from_json(config_file_path,manipulator_name,"DH_PARAMETERS","d6")),
    d1_offset(read_from_json(config_file_path,manipulator_name,"d1_offset","")),
    a2_offset(read_from_json(config_file_path,manipulator_name,"a2_offset","")),
    a3_offset(read_from_json(config_file_path,manipulator_name,"a3_offset","")),
    d4_offset(read_from_json(config_file_path,manipulator_name,"d4_offset","")),
    d5_offset(read_from_json(config_file_path,manipulator_name,"d5_offset","")),
    d6_offset(read_from_json(config_file_path,manipulator_name,"d6_offset","")),
    enable_calibration(read_from_json(config_file_path,manipulator_name,"enable_calibration","")),
    robot_name(manipulator_name),
    config_path(config_file_path),
    ik_wrist_singularity_threshold(read_from_json(config_file_path,manipulator_name,"ik_wrist_singularity_threshold","")),
    max_joint_velocity(read_from_json(config_file_path,manipulator_name,"max_joint_velocity","")),
    max_joint_acceleration(read_from_json(config_file_path,manipulator_name,"max_joint_acceleration","")),
    upper_joint_limit(read_from_json(config_file_path,manipulator_name,"upper_joint_limit","")),
    lower_joint_limit(read_from_json(config_file_path,manipulator_name,"lower_joint_limit","")),
    lookahead_time(read_from_json(config_file_path,manipulator_name,"lookahead_time","")),
    servo_execution_interval(read_from_json(config_file_path,manipulator_name,"servo_execution_interval","")),
    servo_gain(read_from_json(config_file_path,manipulator_name,"servo_gain","")),
    ik_shoulder_singularity_threshold_m(read_from_json(config_file_path,manipulator_name,"ik_shoulder_singularity_threshold_m","")),
    ik_sine_singularity_threshold(read_from_json(config_file_path,manipulator_name,"ik_sine_singularity_threshold","")),
    theta_offset(read_offsets(manipulator_name,"theta_offset","")),
    alpha_offset(read_offsets(manipulator_name,"alpha_offset",""))
    {
        modify_params();
    }
