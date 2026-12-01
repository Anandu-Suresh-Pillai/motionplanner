#include<cstdint>
#include<iostream>
#include<exception>
#include<thread>
#include<chrono>

//private custom libs

#include<robot_types.hpp>
#include<robotdriver.hpp>


namespace robotdriver{



        UR5eDriver::UR5eDriver(const std::string ip , ur_rtde::RTDEReceiveInterface &receive,
        ur_rtde::DashboardClient &dashboard) : RobotDriver(ip), r(receive) , d(dashboard) {};


        //Tries to setup dashboard connection.
        //Returns True if succeeded
        bool UR5eDriver::init_dashboardclient(int attempts , u_int32_t timeout){

            for (int i =0;i<attempts;i++){

                try{

                    d.connect(timeout);
                    return true;
                }

                catch(const std::exception &e){

                    std::cerr<<"\nDashboard Connection Failed "<<i<<" times.";
                    std::cerr<<"\nException : "<<e.what();
                    std::this_thread::sleep_for(std::chrono::seconds(2));

                }

            }

            return false;
        }


        statemachine::State UR5eDriver::GetCurrentState(){

            int32_t  s = r.getSafetyMode();

            if (s>=5 && s<=9){

                return statemachine::State::FAULT;
            }

            if (s == 3){

                return statemachine::State::PROTECTIVE_STOP;
            }

            switch(r.getRuntimeState()){

                case 2: {

                    if (r.getRobotMode() == 7){
                        return statemachine::State::RUNNING;
                    }
                }

                case 4:
                return statemachine::State::PAUSED;

            }

            switch (r.getRobotMode())
            {
                case 3:
                return statemachine::State::POWER_OFF;
                case 5:
                return statemachine::State::IDLE;
                default:
                return statemachine::State::UNKNOWN;

            };
        }        
        

        
        bool UR5eDriver::is_robot_connected(){

            return d.isConnected();
        }


        bool UR5eDriver::is_power_off()  {

            return GetCurrentState() == statemachine::State::POWER_OFF;

        }


        bool UR5eDriver::is_power_on()  {

            std::int32_t mode = r.getRobotMode();

            return (mode == 4);

        }


        bool UR5eDriver::is_state_idle()  {


            return GetCurrentState() == statemachine::State::IDLE;

        }

        bool UR5eDriver::is_state_normal()  {

            std::int32_t mode = r.getRobotMode();

            return (mode == 7 );

        }


        bool UR5eDriver::is_state_running()  {

            std::int32_t mode = r.getRobotMode();
            std::uint32_t p = r.getRuntimeState();


            return (mode == 7 && p == 2);

        }

        bool UR5eDriver::is_state_fault()  {

            std::int32_t s = r.getSafetyMode();

            return (s == 3 || (s>=5 && s<=9));

        }


        bool UR5eDriver::is_state_unknown(){


                return GetCurrentState() == statemachine::State::UNKNOWN;

        }


        bool UR5eDriver::execute_transition(statemachine::Command cmd){


            bool am_i_connected = is_robot_connected();

            if (!is_robot_connected()  && !init_dashboardclient()){

                return false;

        }

            else{

                switch (cmd){

                case statemachine::Command::POWER_OFF:
                d.powerOff();
                break;

                case statemachine::Command::POWER_ON:
                d.powerOn();
                break;

                case statemachine::Command::RELEASE_BRAKES:
                d.brakeRelease();
                break;

                case statemachine::Command::PROGRAM_EXECUTION:
                break;

                case statemachine::Command::WAIT:
                std::this_thread::sleep_for(std::chrono::seconds(2));
                break;

               case statemachine::Command::PAUSE : {
                d.pause();
                std::this_thread::sleep_for(std::chrono::seconds(2));
                break;
               }

               case statemachine::Command::UNPAUSE : {

                try{

                    if(!control_ptr){

                        control_ptr =  std::make_shared<ur_rtde::RTDEControlInterface>(robot_ip);
                    }

                    control_ptr->reuploadScript();
                    std::this_thread::sleep_for(std::chrono::seconds(2));

                }
                catch(const std::exception &e){


                    std::cerr<<"\nError : "<<e.what();
                    return false;

                }
                break;

               }

                case statemachine::Command::DISABLE_PROTECTIVE_STOP:{
                std::this_thread::sleep_for(std::chrono::seconds(5));
                d.unlockProtectiveStop();

                try{

                    if(!control_ptr){

                        control_ptr =  std::make_shared<ur_rtde::RTDEControlInterface>(robot_ip);
                    }

                    control_ptr->reuploadScript();
                    std::this_thread::sleep_for(std::chrono::seconds(2));

                }
                catch(const std::exception &e){


                    std::cerr<<"\nError : "<<e.what();

                }
                break;
                }


                default:
                
                return false;

        };

             return true;


        }

    }

    std::vector<double> UR5eDriver::getActualTcpPose(){

        return r.getActualTCPPose();
    }


    bool UR5eDriver::servoJ(const std::vector<double> &q, double time, double lookahead_time, double gain){

        if(!control_ptr){
            
            control_ptr =  std::make_shared<ur_rtde::RTDEControlInterface>(robot_ip);
        }

        return control_ptr->servoJ(q,0,0,time,lookahead_time,gain);
      
    }

    std::vector<double> UR5eDriver::getActualQ(){

        return r.getActualQ();
    }

    bool UR5eDriver::servoStop(double a){


        if(!control_ptr){
            
            control_ptr =  std::make_shared<ur_rtde::RTDEControlInterface>(robot_ip);
        }

        return control_ptr->servoStop(a);

    }

}