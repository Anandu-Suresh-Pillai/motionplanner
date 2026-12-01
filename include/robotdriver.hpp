#ifndef ROBOTDRIVER_HPP
#define ROBOTDRIVER_HPP

#include<vector>
#include<ur_rtde/rtde_control_interface.h>
#include<ur_rtde/rtde_receive_interface.h>
#include<ur_rtde/dashboard_client.h>
#include<cstdint>
#include<memory>

//private custom libs

#include<robot_types.hpp>


//no of connection attempts while trying to intialise dashboard connection to robot.
constexpr int number_of_connection_attempts = 5;
//timeout in milliseconds while trying to intialise dashboard connection to robot.
constexpr u_int32_t timeout_ms = 5000;
namespace robotdriver{

    class RobotDriver{

        protected:

        std::string robot_ip;

        public:

        explicit RobotDriver(const std::string &s) : robot_ip(s) {}; //intialises parent class with ip

        struct RobotStatusRawData{

            bool connected;

        };


        //returns current state
        virtual statemachine::State GetCurrentState() =0;

        //returns true if power is off
        virtual bool is_power_off() =0;

         //returns true if power is on
        virtual bool is_power_on() =0;

        //returns true if state is idle
        virtual bool is_state_idle() =0;

        //returns true if state is running
        virtual bool is_state_normal()=0;

        //returns true if state is any kind of fault
        virtual bool is_state_fault()=0;

        //returns true if state is not defined by State enum
        virtual bool is_state_unknown() = 0;

        //returns true if robot is connected
        virtual bool is_robot_connected() = 0;

        //checks if program execution is happening
        virtual bool is_state_running()   = 0;

        //returns true if driver can execute the provided command
        virtual bool execute_transition(statemachine::Command c) = 0;


        virtual std::vector<double> getActualTcpPose() = 0;

        virtual std::vector<double> getActualQ() = 0;

        virtual bool servoJ(const std::vector<double> &q, double time, double lookahead_time, double gain) =0;

        virtual bool servoStop(double a = 10) = 0;

        virtual ~RobotDriver() = default;

        

    };

    class UR5eDriver : public RobotDriver{


        public:

        ur_rtde::RTDEReceiveInterface &r;
        ur_rtde::DashboardClient &d;
        //shared pointer to rtde control object 
       //why not pass as input? You cannot create one until you are in running state.
      //so we use ptr to the object  and create it to execute commands once we are past running state. eg) to use reuploadscript();
      std::shared_ptr<ur_rtde::RTDEControlInterface> control_ptr;

        struct UR5eStatusRawData : RobotStatusRawData{

            std::int32_t robot_mode;

            std::int32_t safety_status;
            
            std::vector<std::int32_t> joint_state;


        };

        explicit UR5eDriver(const std::string ip , ur_rtde::RTDEReceiveInterface &receive, ur_rtde::DashboardClient &dashboard);


        bool is_power_off()override;

        bool is_power_on()override;

        bool is_state_idle()override ;

        bool is_state_normal() override;
    
        bool is_state_running() override;

        bool is_state_fault()override;

        bool is_state_unknown()override;

        bool execute_transition(statemachine::Command c) override;

        bool init_dashboardclient(int attempts = number_of_connection_attempts, u_int32_t timeout = timeout_ms);

        std::vector<double> getActualTcpPose() override;

        std::vector<double> getActualQ() override;

        bool servoJ(const std::vector<double> &q,double time, double lookahead_time, double gain) override;

        bool servoStop(double a =10) override; 

        bool is_robot_connected() override;

        statemachine::State GetCurrentState() override;


    };
}

#endif