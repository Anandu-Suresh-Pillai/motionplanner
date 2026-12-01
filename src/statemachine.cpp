#include<algorithm>
#include<unordered_map>
#include<unordered_set>
#include<vector>
#include<queue>
#include<iostream>
#include<chrono>
#include<thread>

//private custom libs

#include<statemachine.hpp>


namespace statemachine{

RobotStateMachine::RobotStateMachine(robotdriver::RobotDriver &d) : r(d) {

}


bool RobotStateMachine::is_transition_possible(const  State &current , const  State &target){


    auto possible_nodes =  state_graph.find(target);

    if (possible_nodes ==  state_graph.end()){

       std::cerr<<"\nState doesnt exist as a key in the State Graph";

        return false;
    }


    std::queue< State> q;

    std::unordered_set<State> visited_nodes = {};

    q.push(current);
    visited_nodes.insert(current);


    while (!q.empty()){

        State state_current = q.front();

        q.pop();

        auto find_key =  state_graph.find(state_current);


        if (find_key ==  state_graph.end()){

            std::cerr<<"\nstate not found";
            return false;

        }

    if(state_current == target){

        return true;
    }

        const std::vector<std::pair<State,Command >> &neighbouring_nodes_commands = find_key->second;



        for ( const auto & [state , command] : neighbouring_nodes_commands){

            auto check = visited_nodes.find(state);

            if (check == visited_nodes.end()){

                visited_nodes.insert(state);
                q.push(state);
                
                trace_back[state] = {state_current , command};
            }

        }

    }

    return false;
}

bool RobotStateMachine::generate_path(State current,  State target){

    state_path.clear();
    trace_back.clear();
    command_path.clear();


    bool result = is_transition_possible(current, target);

    if (result){


        State target_state = target;

        state_path.push_back(target_state);

        while(target_state!=current){

            auto target_state_iterator = trace_back.find(target_state);

            auto [state , command] = target_state_iterator->second;
    
            state_path.push_back(state);  
            command_path.push_back(command); 
            
            target_state = state;
        }

        std::reverse(state_path.begin(), state_path.end());
        std::reverse(command_path.begin(),command_path.end());

        return true;

    }

    else{

        return false;
    }

} 

bool RobotStateMachine::change_states(State current , State target){

    bool transition_valid = generate_path(current , target);

    if (transition_valid){

        int count =0;

        for (const Command &c : command_path){

            bool check = r.execute_transition(c);
            count +=1;

            if (!check){

                std::cerr<<"\n-------Execution Error-------";
                return false;
            }

            int wait = 0;

            while(r.GetCurrentState()!=state_path[count]){

                if (wait<30){

                    std::this_thread::sleep_for(std::chrono::seconds(1));
                    wait+=1;

                }
                
                else{

                std::cerr<<"\nTimeout in state switching ";
                return false;
            }
            }

        }
        return true;

    }

    else{

        std::cerr<<"\n------Transition Between These States is not Possible";
        return false;
    }
}

}