//
// Created by Codex on 13/03/2026.
//

#ifndef LEADER_MIGRATING_HPP
#define LEADER_MIGRATING_HPP

#include "leader.hpp"
#include <cassert>
#include <cstring>
#include <cstdint>

using Param = std::uniform_int_distribution<int>::param_type;

class LeaderMigrating final : public Leader {
public:
    explicit LeaderMigrating(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);
    ~LeaderMigrating() noexcept override;
    bool neighbourhood_explore(Individual* ind, const double& history_val) override;
    void write_operator_profile(std::ostream& os) const;

protected:
    inline void ensure_writable(const int r) {
        if (touched[r] == 0) {
            std::memcpy(pool_routes_[r], w_routes[r], sizeof(int) * node_cap);
            w_routes[r] = pool_routes_[r];
            touched[r] = 1;
        }
    }

    inline void ensure_empty_writable(const int r) {
        assert(r >= 0 && r < route_cap);
        std::memset(pool_routes_[r], 0, sizeof(int) * node_cap);
        w_routes[r] = pool_routes_[r];
        touched[r] = 1;
        w_num_nodes_per_route[r] = 0;
        w_demand_sum_per_route[r] = 0;
    }

    /* ============================ */
    /* Working solution (w_*) + pool */
    int* pool_buf_ = nullptr;
    int** pool_routes_ = nullptr;
    uint8_t* touched = nullptr;

    int** w_routes = nullptr;
    int* w_num_nodes_per_route = nullptr;
    int* w_demand_sum_per_route = nullptr;
    int w_num_routes = 0;
    double w_upper_cost = 0.0;
    const Individual* base_ind_ = nullptr;

    /* ============================ */
    /* Best-prefix snapshot (chain) */
    int* best_buf_ = nullptr;
    int** best_routes_ = nullptr;
    int* best_num_nodes_per_route_ = nullptr;
    int* best_demand_sum_per_route_ = nullptr;
    int best_num_routes_ = 0;
    double best_upper_cost_ = 0.0;

    /* ============================ */
    /* Config / constants / types   */
    static constexpr int kNumIntraNeigh = 3;
    static constexpr int kNumInterNeigh = 4;
    static constexpr int kNumInterEmptyNeigh = 1;
    static constexpr int kNumOps = kNumIntraNeigh + kNumInterNeigh + kNumInterEmptyNeigh;
    static constexpr int kWorstCostDistanceCallsPerMove = 8;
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
    using IntraMemFn = bool (LeaderMigrating::*)(int* route, int length);
    using InterMemFn = bool (LeaderMigrating::*)(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    uint64_t luby_iter = 1;
    int max_chain_len = 1024;

    /* ============================ */
    /* Operator selection (table)   */
    std::array<OpFn, kNumOps> ops{};
    std::array<OpFn, kNumOps> ops_no_cost{};
    std::uniform_int_distribution<int> op_selector; // [0, kNumOps-1]

    bool op_relocate_intra();
    bool op_relocate_inter();
    bool op_swap_intra();
    bool op_swap_inter();
    bool op_2opt_intra();
    bool op_2opt_inter_h2h();
    bool op_2opt_inter_h2t();
    bool op_relocate_inter_empty();

    bool op_relocate_intra_no_cost();
    bool op_relocate_inter_no_cost();
    bool op_swap_intra_no_cost();
    bool op_swap_inter_no_cost();
    bool op_2opt_intra_no_cost();
    bool op_2opt_inter_h2h_no_cost();
    bool op_2opt_inter_h2t_no_cost();
    bool op_relocate_inter_empty_no_cost();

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

    std::array<double, kNumOps> op_time_sec{};
    std::array<long, kNumOps> op_call_counts{};
    std::array<long, kNumOps> op_accept_counts{};

    /* ============================ */
    /* Operators (primitive moves)  */
    void clean_empty_routes(int r1, int r2);

    bool node_relocate_intra(int* route, int length);
    bool node_swap_intra(int* route, int length);
    bool two_opt_intra(int* route, int length);

    bool node_relocate_inter(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_swap_inter(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_head(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_tail(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    bool node_relocate_inter_with_empty_route(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    /* ============================ */
    /* No-cost peer operators       */
    bool node_relocate_intra_direct(int* route, int length);
    bool node_swap_intra_direct(int* route, int length);
    bool two_opt_intra_direct(int* route, int length);

    bool node_relocate_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_swap_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_head_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_tail_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    bool node_relocate_inter_with_empty_route_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    /* ============================ */
    /* Commit helper                */
    void materialize_working_solution(Individual* ind);
    void save_best_snapshot();
    void restore_best_snapshot();

    static int luby_value_u64(uint64_t i) noexcept;
    [[nodiscard]] int next_luby_length();
};

#endif // LEADER_MIGRATING_HPP
