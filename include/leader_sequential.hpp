//
// Created by Yinghao Qin on 21/01/2026.
//

// Here, it is a new style of leader neighbourhood exploration, we call it
// Sequential Heuristic Chain Sampling (SHCS), which sequentially applies multiple operators.
// It is formed a comparison to the single-operator neighbourhood exploration (SONE) in leader_single.cpp

/*
 * Copy-on-Write Working Solution Design (LeaderSequential)
 *
 * In Sequential Heuristic Chain Sampling (SHCS), neighbourhood exploration
 * often applies only one or two operators before being rejected by the
 * acceptance criterion. Naively copying the whole solution at the beginning
 * of each exploration step would therefore introduce significant and
 * unnecessary memory overhead.
 *
 * To avoid this, LeaderSequential adopts a copy-on-write (CoW) strategy:
 *
 *   - The working solution (v_*) initially aliases the current solution
 *     (Individual) at route level.
 *   - A route is copied into a pre-allocated route pool only when it is
 *     actually modified by an operator (ensure_writable).
 *   - Untouched routes remain shared with the original solution without
 *     copying.
 *
 * This design guarantees correctness while significantly reducing memory
 * traffic in short chains, which are dominant in SHCS, and allows efficient
 * route-level updates without full solution duplication.
 */


#ifndef LEADER_SEQUENTIAL_HPP
#define LEADER_SEQUENTIAL_HPP

#include "leader.hpp"

#include <cstring>
#include <array>
#include <cassert>
#include <ostream>

using Param   = std::uniform_int_distribution<int>::param_type;
using Param64 = std::uniform_int_distribution<int64_t>::param_type;

class LeaderSequential final : public Leader {
public:
    explicit LeaderSequential(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);
    ~LeaderSequential() noexcept override;

    bool neighbourhood_explore(Individual* ind, const double& history_val) override;
    void on_after_load(const Individual* ind) override;

    // Step-wise API for external sequential algorithms (e.g., SHSCS).
    void start_chain(const Individual* ind);
    bool apply_random_operator_step();
    bool apply_random_operator_step_no_cost();
    void export_working_individual(Individual* ind);
    [[nodiscard]] double working_upper_cost() const noexcept { return v_upper_cost; }
    [[nodiscard]] int next_chain_length();
    void reset_chain_length() noexcept;
    void write_operator_profile(std::ostream& os) const;

    // ---- SHCS chain control ----
    uint64_t luby_iter = 1;
    int max_chain_len = 1024;

protected:
    // NOTE: must NOT be const.
    // This function mutates working solution state (copy-on-write).
    inline void ensure_writable(int r) {
        if (touched[r] == 0) {
            std::memcpy(pool_routes_[r], v_routes[r], sizeof(int) * node_cap);
            v_routes[r] = pool_routes_[r];
            touched[r] = 1;
        }
    }

    // NOTE: must NOT be const.
    inline void ensure_empty_writable(int r) {
        assert(r >= 0 && r < route_cap);

        std::memset(pool_routes_[r], 0, sizeof(int) * node_cap);
        v_routes[r] = pool_routes_[r];
        touched[r] = 1;
        v_num_nodes_per_route[r] = 0;
        v_demand_sum_per_route[r] = 0;
    }

    /* ============================ */
    /* Working solution (v_*) + pool */
    int*  pool_buf_ = nullptr;        // request a contiguous buffer for pool_routes_
    int** pool_routes_ = nullptr;     // pre-allocated route buffers (pool)
    uint8_t* touched = nullptr;       // touched flags for routes in v_*

    int**  v_routes = nullptr;        // working solution pointers: each pointer to either routes[r] or temp_pool_routes[r]
    int*   v_num_nodes_per_route = nullptr;
    int*   v_demand_sum_per_route = nullptr;
    int    v_num_routes = 0;
    double v_upper_cost = 0.0;
    const Individual* base_ind_ = nullptr; // source individual used to initialize current chain

    /* ============================ */
    /* Function pointer types        */
    using IntraFn = bool (LeaderSequential::*)(int* route, int length);
    using InterFn = bool (LeaderSequential::*)(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    using OpFn = bool (LeaderSequential::*)();

    /* ============================ */
    /* Wrappers (route sampling etc.) */
    bool perform_intra(IntraFn fn);
    bool perform_inter(InterFn fn);
    bool perform_inter_empty(InterFn fn);

    void clean_empty_v_routes(int r1, int r2);

    /* ============================ */
    /* “On” operators (act on given routes) */
    bool node_relocate_intra_on(int* route, int length);
    bool node_swap_intra_on(int* route, int length);
    bool two_opt_intra_on(int* route, int length);

    bool node_relocate_inter_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);
    bool node_swap_inter_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);
    bool two_opt_inter_h2h_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);
    bool two_opt_inter_h2t_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    bool node_relocate_to_empty_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    /* ============================ */
    /* No-cost peer operators       */
    bool node_relocate_intra_direct_on(int* route, int length);
    bool node_swap_intra_direct_on(int* route, int length);
    bool two_opt_intra_direct_on(int* route, int length);

    bool node_relocate_inter_direct_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);
    bool node_swap_inter_direct_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);
    bool two_opt_inter_h2h_direct_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);
    bool two_opt_inter_h2t_direct_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    bool node_relocate_to_empty_direct_on(int* r1, int* r2, int& len1, int& len2, int& load1, int& load2);

    /* ============================ */
    /* Operator set + selection      */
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

    std::array<OpFn, kNumOps> ops{};
    std::array<OpFn, kNumOps> ops_no_cost{};
    std::uniform_int_distribution<int> op_selector; // [0, kNumOps-1]
    bool enable_op_profile = false;
    std::array<double, kNumOps> op_time_sec{};
    std::array<long, kNumOps> op_call_counts{};
    std::array<long, kNumOps> op_move_counts{};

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

    void materialize_working_solution(Individual* ind);

    /* ============================ */
    /* RNG helpers (hot path)        */
    std::uniform_int_distribution<int>     dist_route;
    std::uniform_int_distribution<int>     dist_i;
    std::uniform_int_distribution<int>     dist_j;
    std::uniform_int_distribution<int64_t> dist_pick;

    /* ============================ */
    /* Luby sequence helpers         */
    static int luby_value_u64(uint64_t i) noexcept;
    [[nodiscard]] int next_luby_length();
};

#endif // LEADER_SEQUENTIAL_HPP
