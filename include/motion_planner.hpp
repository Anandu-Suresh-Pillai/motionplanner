#ifndef MOTION_PLANNER_HPP
#define MOTION_PLANNER_HPP

//private custom libs

#include<statemachine.hpp>
#include<math_utilities.hpp>
#include<config_reader.hpp>
#include<ik.hpp>

class MotionPlanner{



    public:

    std::vector<std::vector<double>> planned_path = {};
    Config config;
    robotdriver::RobotDriver &driver;

    //constructor
    MotionPlanner(const Config &c, robotdriver::RobotDriver &d);

    bool generate_path(const std::vector<double> &target_pose, double execution_time);
    bool execute_plannned_path();


};


#endif