#ifndef STATEMACHINE_HPP
#define STATEMACHINE_HPP

//private custom libs
#include<robot_types.hpp>
#include<robotdriver.hpp>

namespace statemachine{


    class RobotStateMachine{

        protected:
        robotdriver::RobotDriver &r;

        public:

        explicit RobotStateMachine(robotdriver::RobotDriver &d);

        //contains  {parent , {child , command}} for the path taken by BFS.
        std::unordered_map< State ,  std::pair<State,Command>> trace_back = {};
        //contains the states between the current and target while including them both.
        std::vector<State> state_path = {};
        //contains the commands to be executed for transitioning from current to target state.
        std::vector<Command> command_path = {}; 

        //returns true if transition is possible between the current and target state.
        bool is_transition_possible(const State &current_state, const State &target_state);

        //returns true if transition is possible between states and stores the produced path and commands in their respective vectors.
        bool generate_path(State current_state, State target_state);

        //returns true once state transition checks and transition ifself is done.
        bool change_states(State current_state, State target_state);

        
    
    };

    

}

#endif