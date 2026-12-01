#include<robotdriver.hpp>
#include<config_reader.hpp>
#include<motion_planner.hpp>
#include<string>


int main(){


    std::string config_path = "/home/anandu/motionplanner/config/config.json";

    Config config(config_path,"UR5e");

    std::string ip = "172.17.0.2";

    ur_rtde::RTDEReceiveInterface r(ip);

    ur_rtde::DashboardClient d(ip);

    robotdriver::UR5eDriver driver(ip,r,d);

    MotionPlanner planner(config,driver);

    std::cout<<"\nMove the robot to the target pose and press y to capture pose : ";

    char s;
    std::cin>>s;

    if(s=='y' || s=='Y'){

        std::vector<double> target = r.getActualTCPPose();

        std::cout<<"\nTarget tcp pose ";

        std::cout<<"\n";

        for(double a  : target){

            std::cout<<a<<" ";
        }

        std::cout<<"\nJoint Angles at Target tcp pose ";
        std::cout<<"\n";

        for(double f  : r.getActualQ()){

            std::cout<<f<<" ";
        }


        std::cout<<"\n-----Move the robot to the pose from which you want to start motion planning------ ";
        std::cout<<"\nMove the robot to the homepose  and press y :  ";
        char v;
        std::cin>>v;

        if(v=='y' || v=='Y'){


                if(planner.generate_path(target,4)){

        std::cout<<"\nsize of path after planning : "<<planner.planned_path.size();

        std::cout<<"\n-----Path Generation Completed-----";
        std::cout<<"\nPress y to move the robot :  ";
        char c;
        std::cin>>c;

        if(c=='y' ||c== 'Y'){

            std::cout<<"\nsize of path before execution : "<<planner.planned_path.size();

            bool servo = planner.execute_plannned_path();

            if(servo){

                std::cout<<"\nExecution Finished";

                std::cout<<"\nupdated code";
                std::cout<<"\nfinal tcp pose ";
                std::cout<<"\n";



                for(double d : r.getActualTCPPose()){

                    std::cout<<d<<" ";
                }
                std::cout<<"\nfinal joint angles";
                std::cout<<"\n";

                for(double e : r.getActualQ()){

                    std::cout<<e<<" ";
                }
                return 0;
            }

            else{

                std::cerr<<"\nExecution Failed";
                return 1;
            }
        }
    }

        }

}

    else{

        std::cout<<"\nInvalid Choice";
        return 1;
    }


}    

    

