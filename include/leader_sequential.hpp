//
// Created by Yinghao Qin on 21/01/2026.
//

// Here, it is a new style of leader neighbourhood exploration, we call it
// Sequential Heuristic Chain Sampling (SHCS), which sequentially applies multiple operators.
// It is formed a comparison to the single-operator neighbourhood exploration (SONE) in leader_single.cpp


#ifndef LEADER_SEQUENTIAL_HPP
#define LEADER_SEQUENTIAL_HPP

#include "leader.hpp"

using Param = std::uniform_int_distribution<int>::param_type;

class LeaderSequential final : public Leader {
public:
    // A temporary solution used in the sequential solution chain, which will be updated at each move.
    int** temp_routes = nullptr;
    int temp_num_routes = 0;
    int* temp_num_nodes_per_route = nullptr;
    int* temp_demand_sum_per_route = nullptr;
    double temp_upper_cost = 0.0;

    std::uniform_int_distribution<int> dist_move_selector;

    std::uniform_int_distribution<int> dist_route;
    std::uniform_int_distribution<int> dist_i;
    std::uniform_int_distribution<int> dist_j;

    // Luby sequence state
    uint64_t luby_iter = 1;
    int max_chain_len = 1024;

    explicit LeaderSequential(std::mt19937& engine, Case *instance, Preprocessor *preprocessor);
    void on_after_load(const Individual* ind) override;
    bool neighbourhood_explore(Individual* ind, const double& history_val) override;

    /* =========================================================== */
    // Sequential Heuristic Chain Sampling (SHCS) operators
    // For each operator(heuristic), we are doing:
    //     select a single route/ route pairs randomly
    //     select node i and j randomly
    //     apply the move, update the temporary solution
    bool two_opt_intra_sample();
    bool two_opt_inter_sample_head_to_head(); // head-to-head 2-opt between two routes
    bool two_opt_inter_sample_head_to_tail(); // head-to-tail 2-opt between two routes
    bool node_relocation_intra_sample(); // head-to-tail node relocation between two routes
    bool node_relocation_inter_sample(); // three-arcs exchange between two routes
    bool node_swap_intra_sample();  // four-arcs exchange within a single route
    bool node_swap_inter_sample();  // four-arcs exchange between two routes
    bool node_relocation_inter_sample_to_empty_route(); // relocate one node from a route to an empty route
    void clean_empty_temp_routes(int r1, int r2); // clean possible empty routes after move

    static int luby_value_u64(uint64_t i);
    [[nodiscard]] int next_luby_length();
    void reset_luby(); // TODO: Do we need to reset the luby sequence?
};

#endif //LEADER_SEQUENTIAL_HPP
