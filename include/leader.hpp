//
// Created by Yinghao Qin on 22/01/2026.
//

#ifndef LEADER_HPP
#define LEADER_HPP

#include "case.hpp"
#include "preprocessor.hpp"
#include "individual.hpp"
#include <unordered_set>
#include <vector>
#include <random>
#include <utility>
#include <array>
#include <cstdint>

class Leader {
protected:
    enum class AcceptRule : uint8_t { Greedy, Late};

    [[nodiscard]] inline bool accept(const AcceptRule rule, const double change) const noexcept {
        return rule == AcceptRule::Greedy ? greedy_accept(change) : late_accept(change);
    }

    [[nodiscard]] static inline bool greedy_accept(const double change) noexcept {
        return change < -EPSILON;
    }

    [[nodiscard]] inline bool late_accept(const double change) const noexcept {
        return upper_cost + change < history_cost || change < -EPSILON;
    }

    using IntraGreedyMemFn = bool (Leader::*)(int*, int, AcceptRule);
    using InterGreedyMemFn = bool (Leader::*)(int*, int*, int&, int&, int&, int&, AcceptRule);

    static constexpr int kNumIntraGreedy = 7;
    static constexpr int kNumInterGreedy = 8;
    std::array<IntraGreedyMemFn, kNumIntraGreedy> intra_greedy_moves{};
    std::array<InterGreedyMemFn, kNumInterGreedy> inter_greedy_moves{};

    static constexpr int kGreedyChoices = kNumIntraGreedy + kNumInterGreedy;
    std::array<int, kGreedyChoices> greedy_move_indices{};

    std::unordered_set<std::pair<int, int>, PairHash> route_pairs;

    int* temp_r1 = nullptr;
    int* temp_r2 = nullptr;
    int temp_buffer_size = 0;

    void prepare_temp_buffers(int required_size);
    void prepare_greedy_moves();
public:
    Case* instance = nullptr;
    Preprocessor* preprocessor = nullptr;
    std::mt19937& random_engine;

    int route_cap = 0;
    int node_cap = 0;
    int** routes = nullptr;
    int num_routes = 0;
    int* num_nodes_per_route = nullptr;
    int* demand_sum_per_route = nullptr;
    double upper_cost = 0.0;
    double history_cost = 0.0;

    Leader(std::mt19937& engine, Case* instance, Preprocessor* preprocessor);
    virtual ~Leader() noexcept;

    virtual void load_individual(const Individual* ind);
    virtual void export_individual(Individual* ind) const;
    virtual void on_after_load(const Individual* /*ind*/) {}

    static void relocate_pos(int* route, int from, int to);

    /* =========================================================== */
    /* Neighbourhood exploration */
    // ---- The DIFFERENCE point: neighbourhood exploration ----
    // Implement different version of neighbourhood exploration strategies
    virtual bool neighbourhood_explore(Individual* ind, const double& history_val) = 0;

    /* =========================================================== */
    /* Greedy search until local optimum */
    void greedy_descent(Individual* ind);

    bool perform_intra_move_greedy(IntraGreedyMemFn fn);
    bool perform_inter_move_greedy(InterGreedyMemFn fn);
    // basic operators - neighbourhood size O(n^2)
    bool move1_intra_impro(int* route, int length, AcceptRule rule); // if U is ahead of V, then move U to the behind of V; otherwise, move U to the ahead of V
    bool move1_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move2_intra_impro(int* route, int length, AcceptRule rule);
    bool move2_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move3_intra_impro(int* route, int length, AcceptRule rule);
    bool move3_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move4_intra_impro(int* route, int length, AcceptRule rule);
    bool move4_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move5_intra_impro(int* route, int length, AcceptRule rule);
    bool move5_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move6_intra_impro(int* route, int length, AcceptRule rule);
    bool move6_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move7_intra_impro(int* route, int length, AcceptRule rule);
    bool move8_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);
    bool move9_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, AcceptRule rule);

    friend std::ostream& operator<<(std::ostream& os, const Leader& leader);
};

#endif //LEADER_HPP
