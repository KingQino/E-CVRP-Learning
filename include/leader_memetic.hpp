//
// Created by Codex on 28/04/2026.
//

#ifndef LEADER_MEMETIC_HPP
#define LEADER_MEMETIC_HPP

#include "leader.hpp"

class LeaderMemetic final : public Leader {
public:
    explicit LeaderMemetic(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);
    bool neighbourhood_explore(Individual* ind, const double& history_val) override;

private:
    static constexpr int kNumIntraOps = 7;
    static constexpr int kNumInterOps = 8;
    static constexpr int kNumOps = kNumIntraOps + kNumInterOps;

    using IntraMoveFn = bool (LeaderMemetic::*)(int*, int, AcceptRule);
    using InterMoveFn = bool (LeaderMemetic::*)(int*, int*, int&, int&, int&, int&, AcceptRule);

    std::array<IntraMoveFn, kNumIntraOps> intra_ops{};
    std::array<InterMoveFn, kNumInterOps> inter_ops{};
    std::array<int, kNumOps> op_order{};
    std::uniform_int_distribution<int> dist_route;

    bool perform_intra_move_random(IntraMoveFn fn);
    bool perform_inter_move_random(InterMoveFn fn);
    void clean_empty_routes(int r1, int r2);
};

#endif // LEADER_MEMETIC_HPP
