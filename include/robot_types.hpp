#ifndef ROBOT_TYPES_HPP
#define ROBOT_TYPES_HPP

#include<string>
#include<unordered_map>
#include<vector>

namespace statemachine {


//Enum State contains all the possible states. 
//To modify states , update this enum , Command enum and the state_graph
            enum class State{

            POWER_OFF,
            IDLE,
            NORMAL,
            RUNNING,
            PAUSED,
            PROTECTIVE_STOP,
            FAULT,
            UNKNOWN
        };


//Enum Command contains all the possible commands 
        enum class Command{

            POWER_OFF,
            POWER_ON,
            RELEASE_BRAKES,
            PAUSE,
            UNPAUSE,
            //TRIGGER_PROTECTIVE_STOP,
            DISABLE_PROTECTIVE_STOP,
            STOP,
            WAIT,
            RECOVER,
            PROGRAM_EXECUTION
        };

//state_graph represents the connection between states and the commands required to transition between them
//format
//current_state : {{possible_target_state_1 , command required to transition to possible_target_state_1} 
// , {possible_target_state_2 , command required to transition to possible_target_state_2}}
inline std::unordered_map<State, std::vector<std::pair<State, Command>>> state_graph = {

    {State::POWER_OFF, {
            {State::IDLE, Command::POWER_ON}
           }
        },

    {State::IDLE, {
        {State::POWER_OFF, Command::POWER_OFF},
        {State::NORMAL, Command::RELEASE_BRAKES}
    }
    },


    {State::NORMAL , {

        {State::POWER_OFF , Command::POWER_OFF},
        {State::RUNNING , Command::PROGRAM_EXECUTION}
    }

    },

    {State::RUNNING, {
        {State::PAUSED , Command::PAUSE},
        {State::POWER_OFF, Command::POWER_OFF}
       
        
    }
    },

    {State::PROTECTIVE_STOP, {
        {State::RUNNING, Command::DISABLE_PROTECTIVE_STOP},
    }
    },


    {State::PAUSED , {

        {State::RUNNING , Command::UNPAUSE},
        {State::POWER_OFF , Command::POWER_OFF}
    }
    },

    {State::FAULT, {
            {State::POWER_OFF, Command::RECOVER}
           }
        }

};

//Helper to convert state enum into string

inline std::string convert_state_into_string(State s){

    switch(s){

        case State::POWER_OFF:
        return "POWER_OFF";
        break;

        case State::RUNNING:
        return "RUNNING";
        break;

        case State::IDLE:
        return "IDLE";
        break;

        case State::NORMAL:
        return "NORMAL";
        break;

        case State::FAULT:
        return "FAULT";
        break;

        case State::PAUSED:
        return "PAUSED";
        break;

        case State::PROTECTIVE_STOP:
        return "PROTECTIVE_STOP";
        break;

        default:
        return "UNKNOWN";
    }


};

//Helper to convert command enum into string

inline std::string convert_command_into_string(Command c) {

    switch(c) {

        case Command::POWER_OFF:
            return "POWER_OFF";

        case Command::POWER_ON:
            return "POWER_ON";

        case Command::RELEASE_BRAKES:
            return "RELEASE_BRAKES";

        case Command::STOP:
            return "STOP";

        case Command::WAIT:
            return "WAIT";

        case Command::RECOVER:
            return "RECOVER";

        case Command::UNPAUSE:
            return "UNPAUSE";

        case Command::PAUSE:
            return "PAUSE";

        case Command::DISABLE_PROTECTIVE_STOP:
            return "DISABLE_PROTECTIVE_STOP";

        default:
            return "UNKNOWN";
    }
};

}

#endif