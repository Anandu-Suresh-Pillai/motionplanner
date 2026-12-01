#include<algorithm>
#include<vector>
#include<chrono>
#include<thread>
#include<iostream>
#include<limits>

//private custom libs

#include<statemachine.hpp>
#include<math_utilities.hpp>
#include<config_reader.hpp>
#include<ik.hpp>
#include<motion_planner.hpp>

    MotionPlanner::MotionPlanner(const Config &c, robotdriver::RobotDriver &d) : config(c) , driver(d) {}


    bool MotionPlanner::generate_path(const std::vector<double> &target_pose, double execution_time){


    planned_path.clear();

    if(target_pose.size() !=6){

        std::cerr<<"\nTarget tcp pose is not of correct size";
        return false;
    }

    if(execution_time == std::numeric_limits<double>::quiet_NaN() || execution_time <=0){

        std::cerr<<"\nInvalid execution time ";
        return false;
    }


    std::vector<double> initial_pose =  driver.getActualTcpPose();
    Eigen::Matrix4d intial_t = tcp_pose_to_transformation_matrix(initial_pose);

    std::vector<double> init_angles = driver.getActualQ();

    Eigen::Matrix<double,1,6> initial_joint_angles = Eigen::Map<const Eigen::Matrix<double,1,6>>(init_angles.data(),init_angles.size());

    Eigen::Matrix4d target_t = tcp_pose_to_transformation_matrix(target_pose);

    Eigen::Matrix<double,1,6> target_joint_angles = select_closest_elbow_up_solution(target_t.block<3,1>(0,3), target_t.block<3,3>(0,0),initial_joint_angles, config);

    if(!is_selected_ik_valid(target_joint_angles)){

        std::cerr<<"\nIk solution contains NaN or infinity";
        planned_path.clear();
        return false;
        
    }
 
    Eigen::Matrix<double,1,6> delta_unchecked = (target_joint_angles - initial_joint_angles);


    //checking if intial and final joint angles are the same
    if(delta_unchecked.cwiseAbs().maxCoeff()<1e-6){

        std::vector<double> init_final_equal(initial_joint_angles.data(), initial_joint_angles.data()+initial_joint_angles.size());

        planned_path.push_back(init_final_equal);
        return true;
    }

    Eigen::Matrix<double,1,6> delta;

    //finding nearest values to pi multiple for minimizing joint motion
    for (int i = 0; i<delta_unchecked.size();i++){

        delta(i) = std::remainder(delta_unchecked(i),2.0*M_PI);
    }


    Eigen::Matrix<double,1,6> max_time_for_velocity = (1.875/config.max_joint_velocity)*delta.cwiseAbs();

    Eigen::Matrix<double,1,6> max_time_for_acceleration = (((10*sqrt(3)/3)/config.max_joint_acceleration)*delta.cwiseAbs()).cwiseSqrt();

    double dt = config.servo_execution_interval/1000.0;
    
    double time = std::max(max_time_for_acceleration.maxCoeff(), max_time_for_velocity.maxCoeff());


    execution_time = std::max(std::ceil(execution_time/dt) * dt, std::ceil(time/dt) * dt);

    int number_of_samples = execution_time*500 + 1;

    double t = 0.0;
    std::cerr << "\n[dbg] vmax=" << config.max_joint_velocity
          << " amax=" << config.max_joint_acceleration
          << " delta=" << delta
          << " t_vel=" << max_time_for_velocity
          << " t_acc=" << max_time_for_acceleration;


    for(int i =0 ; i<number_of_samples; i++){

        t = i*dt;

        //quintic equation
        Eigen::Matrix<double,1,6> next_joint_angles = initial_joint_angles + delta*
                                              
        (10* ((pow(t,3))/pow(execution_time,3)) - 15 *((pow(t,4))/pow(execution_time,4)) + 6*((pow(t,5))/pow(execution_time,5)));

        
        if(is_within_joint_limits(next_joint_angles,config.upper_joint_limit, config.lower_joint_limit)){


            if(!is_near_singularity(next_joint_angles,config)){

                std::vector<double> out(next_joint_angles.data(), next_joint_angles.data()+next_joint_angles.size());

                planned_path.push_back(out);

            }

            else{

                std::cerr<<"\nPlanned Path Contains Singularity";
                planned_path.clear();
                return false;
            }

        }

        else{

            std::cerr<<"\nJoint Limit exceeded";
            std::cerr<<"\nPath Could not be Created";
            planned_path.clear();
            return false;
        }

    }

    if(!planned_path.empty()){

    std::cerr<<"\nPath Was Succesfully Created";
    return true; 
    }

    return false;
}

bool MotionPlanner::execute_plannned_path(){

    if(planned_path.empty()){

        std::cerr<<"\nPlanned path vector is empty";
        return false;
    }


    auto cycle_time = std::chrono::steady_clock::now();

    bool finished_execution = false;

    for(int i =0 ; i<planned_path.size();i++){

        cycle_time = cycle_time + std::chrono::milliseconds((int) config.servo_execution_interval);

        finished_execution = driver.servoJ(planned_path[i],config.servo_execution_interval/1000.0,config.lookahead_time,config.servo_gain);

        if(!finished_execution){

            std::cerr<<"\nServoJ Execution Error";
            driver.servoStop();
            return false;
        }

        std::this_thread::sleep_until(cycle_time);
        
    }

    return finished_execution;
}


