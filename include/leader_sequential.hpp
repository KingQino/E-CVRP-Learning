//
// Created by Yinghao Qin on 21/01/2026.
//

// Here, it is a new style of leader neighbourhood exploration, we call it
// Sequential Heuristic Chain Sampling (SHCS), which sequentially applies multiple operators.
// It is formed a comparison to the single-operator neighbourhood exploration (SONE) in leader_single.cpp


#ifndef LEADER_SEQUENTIAL_HPP
#define LEADER_SEQUENTIAL_HPP

#include "leader.hpp"

class LeaderSequential {
public:
    // A temporary solution used in the sequential solution chain, which will be updated at each move.
    int** temp_routes;
    int temp_num_routes;
    int* temp_num_nodes_per_route;
    int* temp_demand_sum_per_route;
    double temp_upper_cost;

    LeaderSequential(Case* instance, Preprocessor* preprocessor);
    ~LeaderSequential();


};

#endif //LEADER_SEQUENTIAL_HPP
