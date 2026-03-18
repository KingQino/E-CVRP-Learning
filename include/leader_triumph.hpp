//
// Created by Codex on 18/03/2026.
//

#ifndef LEADER_TRIUMPH_HPP
#define LEADER_TRIUMPH_HPP

#include "leader.hpp"
#include "leader_single.hpp"

#include <array>
#include <memory>

using Param = std::uniform_int_distribution<int>::param_type;

class LeaderTriumph final : public Leader {
public:
    explicit LeaderTriumph(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);

    bool neighbourhood_explore(Individual* ind, const double& history_val) override;
    bool macro_perturb(Individual* ind, const double& history_val, int strength_level);
    void write_operator_profile(std::ostream& os) const;

private:
    static constexpr int kNumIntraNeigh = 3;
    static constexpr int kNumInterNeigh = 4;
    static constexpr int kNumInterEmptyNeigh = 1;
    static constexpr int kNumOps = kNumIntraNeigh + kNumInterNeigh + kNumInterEmptyNeigh;
    static constexpr int kWorstCostDistanceCallsPerMove = 8;
    static inline constexpr std::array<int, 4> kMacroMultipliers = {2, 4, 8, 12};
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

    using NoCostOpFn = bool (LeaderTriumph::*)();
    using NoCostIntraMemFn = bool (LeaderTriumph::*)(int* route, int length);
    using NoCostInterMemFn = bool (LeaderTriumph::*)(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    LeaderSingle exploit_;
    std::unique_ptr<Individual> perturb_candidate_;

    int max_attempts = 0;
    int max_chain_len = 1024;

    std::array<NoCostOpFn, kNumOps> ops_no_cost{};
    std::uniform_int_distribution<int> op_selector;
    std::uniform_int_distribution<int> dist_route;
    std::uniform_int_distribution<int> dist_i;
    std::uniform_int_distribution<int> dist_j;

    long macro_calls_ = 0;
    long macro_accepts_ = 0;

    bool op_relocate_intra_no_cost();
    bool op_relocate_inter_no_cost();
    bool op_swap_intra_no_cost();
    bool op_swap_inter_no_cost();
    bool op_2opt_intra_no_cost();
    bool op_2opt_inter_h2h_no_cost();
    bool op_2opt_inter_h2t_no_cost();
    bool op_relocate_inter_empty_no_cost();

    bool perform_intra_move_no_cost(NoCostIntraMemFn fn);
    bool perform_inter_move_no_cost(NoCostInterMemFn fn);
    bool perform_inter_move_with_empty_route_no_cost(NoCostInterMemFn fn);

    void clean_empty_routes(int r1, int r2);

    bool node_relocate_intra_direct(int* route, int length);
    bool node_relocate_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_swap_intra_direct(int* route, int length);
    bool node_swap_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_intra_direct(int* route, int length);
    bool two_opt_inter_head_to_head_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool two_opt_inter_head_to_tail_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);
    bool node_relocate_inter_with_empty_route_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2);

    [[nodiscard]] int compute_macro_chain_length(int strength_level, int route_count) const;
    [[nodiscard]] int compute_short_repair_steps(int chain_length) const;
    void commit_candidate_upper_state(const Individual* src, Individual* dst) const;
};

#endif // LEADER_TRIUMPH_HPP
