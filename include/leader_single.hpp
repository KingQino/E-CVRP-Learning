//
// Created by Yinghao Qin on 09/06/2025.
//
// Make an official naming for the upper-level neighbourhood exploration,
// i.e., "Single-Operator Neighbourhood Exploration",
// which selects one operator at a time to the incumbent solution (maybe attempts up to multiple times).


#ifndef LEADER_SINGLE_HPP
#define LEADER_SINGLE_HPP

#include "leader.hpp"

class LeaderSingle final : public Leader {
public:
    std::uniform_int_distribution<> move_type_selector;
    int max_attempts;

    explicit LeaderSingle(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);
    bool neighbourhood_explore(Individual* ind, const double& history_val) override;
    void on_after_load(const Individual* ind) override;

    /* =========================================================== */
    /* Random walk */
    bool random_walk(Individual* ind, const double& history_val);    // Random walk exploration with late acceptance criteria
    bool action_walk(const double& history_val, int action); // Action-based exploration with late acceptance criteria

    bool two_opt_for_single_route(int* route, int length);
    bool two_opt_intra_for_individual();
    bool node_relocation_for_single_route(int* route, int length);
    bool node_relocation_intra_for_individual(); // three-arcs exchange, intra-route
    bool node_relocation_between_two_routes(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_relocation_inter_for_individual(); // three-arcs exchange, inter-route
    bool node_exchange_for_single_route(int* route, int length);
    bool node_exchange_intra_for_individual();   // four-arcs exchange, intra-route
    bool node_exchange_between_two_routes(int* route1, int* route2, int length1, int length2, int& loading1, int& loading2);
    bool node_exchange_inter_for_individual();   // four-arcs exchange, inter-route

    void clean_empty_routes(int r1, int r2); // clean possible empty routes after move
    bool perform_intra_move(const std::function<bool(int*, int)>& move_func) const;
    bool perform_inter_move(const std::function<bool(int*, int*, int&, int&, int&, int&)>& move_func);
    bool perform_inter_move_with_empty_route(const std::function<bool(int*, int*, int&, int&, int&, int&)>& move_func);
    bool move8_inter(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2); // 2-opt inter-route move 1
    bool move9_inter(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2); // 2-opt inter-route move 2
    bool move1_inter_with_empty_route(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    // move8: head-to-head two-way 2-opt
    // move9: tail-to-tail two-way 2-opt
    // move1: insert one customer from route1 to new empty route

};

#endif //LEADER_SINGLE_HPP
