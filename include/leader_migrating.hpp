//
// Created by Codex on 13/03/2026.
//

#ifndef LEADER_MIGRATING_HPP
#define LEADER_MIGRATING_HPP

#include "leader.hpp"

using Param = std::uniform_int_distribution<int>::param_type;

class LeaderMigrating final : public Leader {
public:
    explicit LeaderMigrating(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);
    ~LeaderMigrating() noexcept override;
    bool neighbourhood_explore(Individual* ind, const double& history_val) override;
    void write_operator_profile(std::ostream& os) const;

    void light_perturb(Individual* ind);
    void moderate_perturb(Individual* ind);
    void strong_perturb(Individual* ind);
    void perturb(Individual* ind);

    int max_attempts = 0;
    int max_chain_len = 1024;
    int last_light_target_changed_routes = 0;
    int last_light_changed_routes = 0;
    int last_light_attempt_count = 0;
    int last_moderate_target_changed_routes = 0;
    int last_moderate_changed_routes = 0;
    int last_moderate_attempt_count = 0;
    int last_strong_target_changed_routes = 0;
    int last_strong_changed_routes = 0;
    int last_strong_attempt_count = 0;

protected:
    /* ==================================================================================== */
    /* ============================ Neighbourhood Exploration ============================= */
    /* ==================================================================================== */

    /* Config / constants / types   */
    static constexpr int kNumIntraNeigh = 3;
    static constexpr int kNumInterNeigh = 4;
    static constexpr int kNumInterEmptyNeigh = 1;
    static constexpr int kNumOps = kNumIntraNeigh + kNumInterNeigh + kNumInterEmptyNeigh;
    static inline constexpr std::array<const char*, kNumOps> kOpLabels = {
        "M1_relocate_intra",
        "M2_relocate_inter",
        "M3_swap_intra",
        "M4_swap_inter",
        "M5_2opt_intra",
        "M6_2opt_inter_h2h",
        "M7_2opt_inter_h2t",
        "M8_relocate_inter_empty"
    };

    using OpFn       = bool (LeaderMigrating::*)();
    using IntraMemFn = bool (LeaderMigrating::*)(int* route, int length, AcceptRule);
    using InterMemFn = bool (LeaderMigrating::*)(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2,
        AcceptRule);

    /* ============================ */
    /* Operator selection (table)   */
    std::array<OpFn, kNumOps> ops{};
    std::uniform_int_distribution<int> op_selector; // [0, kNumOps-1]

    bool op_relocate_intra();
    bool op_relocate_inter();
    bool op_swap_intra();
    bool op_swap_inter();
    bool op_2opt_intra();
    bool op_2opt_inter_h2h();
    bool op_2opt_inter_h2t();
    bool op_relocate_inter_empty();

    /* ============================ */
    /* Neighbourhood operator wrappers       */
    bool perform_intra_move(IntraMemFn fn);
    bool perform_inter_move(InterMemFn fn);
    bool perform_inter_move_with_empty_route(InterMemFn fn);

    /* ============================ */
    /* RNG helpers (hot path)       */
    std::uniform_int_distribution<int> dist_route;
    std::uniform_int_distribution<int> dist_i;
    std::uniform_int_distribution<int> dist_j;

    bool enable_op_profile = false;
    std::array<double, kNumOps> op_time_sec{};
    std::array<long, kNumOps> op_call_counts{};
    std::array<long, kNumOps> op_accept_counts{};

    /* ============================ */
    /* Operators (primitive moves)  */
    void clean_empty_routes(int r1, int r2);

    bool node_relocate_intra(int* route, int length, AcceptRule rule);
    bool node_swap_intra(int* route, int length, AcceptRule rule);
    bool two_opt_intra(int* route, int length, AcceptRule rule);

    bool node_relocate_inter(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool node_swap_inter(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool two_opt_inter_head_to_head(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool two_opt_inter_head_to_tail(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);

    bool node_relocate_inter_with_empty_route(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);

    /* ==================================================================================== */
    /* ================================= Perturbation ===================================== */
    /* ==================================================================================== */

    using IntraMemNoCostFn = bool (LeaderMigrating::*)(int* route, int length);
    using InterMemNoCostFn = bool (LeaderMigrating::*)(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    /* ============================ */
    /* Strong perturbation */
    static constexpr int kNumPerturbOps = 7;
    std::array<OpFn, kNumOps> ops_no_cost{};
    std::array<OpFn, kNumPerturbOps> perturb_ops_no_cost{};
    std::uniform_int_distribution<int> perturb_op_selector; // [0, kNumPerturbOps-1]

    // used for long solution chain perturbation, to avoid excess budget consumption
    int** w_routes = nullptr;
    int* w_num_nodes_per_route = nullptr;
    int* w_demand_sum_per_route = nullptr;
    int w_num_routes = 0;
    double w_upper_cost = 0.0;
    std::vector<int> w_touched_route;
    void load_ind_to_working_state(const Individual* ind);
    void export_working_state_to_ind(Individual* ind) const;
    void reset_working_touched_routes();
    bool mark_working_route_touched(int route);
    int count_working_touched_routes() const;

    bool op_relocate_intra_no_cost();
    bool op_relocate_inter_no_cost();
    bool op_swap_intra_no_cost();
    bool op_swap_inter_no_cost();
    bool op_2opt_intra_no_cost();
    bool op_2opt_inter_h2h_no_cost();
    bool op_2opt_inter_h2t_no_cost();
    bool op_relocate_inter_empty_no_cost();
    bool op_relocate2_inter_empty_no_cost();
    bool op_relocate3_inter_empty_no_cost();

    bool perform_intra_move_no_cost(IntraMemNoCostFn fn);
    bool perform_inter_move_no_cost(InterMemNoCostFn fn);
    bool perform_inter_move_with_empty_route_no_cost(InterMemNoCostFn fn);

    // Level 2 moderate/strong perturbation operators (No-cost, no acceptance check, suitable for chain application)
    bool node_relocate_intra_direct(int* route, int length);
    bool node_swap_intra_direct(int* route, int length);
    bool two_opt_intra_direct(int* route, int length);
    bool node_relocate_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_swap_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_head_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_tail_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_relocate_inter_with_empty_route_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_relocate2_inter_with_empty_route_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_relocate3_inter_with_empty_route_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    /* ============================ */
    /* Light/Moderate perturbation */
    static constexpr int kNumLightPerturbOps = 5;
    std::array<OpFn, kNumLightPerturbOps> perturb_light_ops{};
    std::uniform_int_distribution<int> perturb_light_op_selector; // [0, kNumLightPerturbOps-1]
    int light_perturb_changed_routes = 0;

    static constexpr int kNumModeratePerturbOps = 5;
    std::array<OpFn, kNumModeratePerturbOps> perturb_moderate_ops{};
    std::uniform_int_distribution<int> perturb_moderate_op_selector; // [0, kNumModeratePerturbOps-1]
    int moderate_perturb_changed_routes = 0;

    bool op_relocate_intra_light();
    bool op_relocate_inter_light();
    bool op_swap_intra_light();
    bool op_swap_inter_light();
    bool op_2opt_intra_light();
    bool op_2opt_inter_h2h_light();
    bool op_2opt_inter_h2t_light();
    bool op_relocate_inter_with_empty_route_light();

    bool perform_intra_move_light(IntraMemNoCostFn fn);
    bool perform_inter_move_light(InterMemNoCostFn fn);
    bool perform_inter_move_with_empty_route_light(InterMemNoCostFn fn);

    // Level 1 light perturbation operators (with cost calculation, no acceptance check)
    bool node_relocate_intra_light(int* route, int length);
    bool node_swap_intra_light(int* route, int length);
    bool two_opt_intra_light(int* route, int length);
    bool node_relocate_inter_light(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_swap_inter_light(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_head_light(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_tail_light(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_relocate_inter_with_empty_route_light(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
};

#endif // LEADER_MIGRATING_HPP
