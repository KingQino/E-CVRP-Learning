//
// Created by Yinghao Qin on 22/01/2026.
//

#ifndef LEADER_HPP
#define LEADER_HPP

#include "case.hpp"
#include "preprocessor.hpp"
#include "individual.hpp"
#include <functional>  // For std::function
#include <unordered_set>
#include <vector>
#include <random>
#include <utility>
#include <ostream>

using AcceptanceFunc = std::function<bool(const double& change, const double& temperature)>;

class Leader {
protected:
    [[nodiscard]] static bool greedy_accept(const double& change, const double& temperature);
    [[nodiscard]] bool late_accept(const double& change) const;

    using IntraGreedyFunc = std::function<bool(int*, int, double)>;
    using InterGreedyFunc = std::function<bool(int*, int*, int&, int&, int&, int&, double)>;
    std::vector<IntraGreedyFunc> intra_greedy_moves;
    std::vector<InterGreedyFunc> inter_greedy_moves;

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

    void clean();
    virtual void load_individual(const Individual* ind);
    void export_individual(Individual* ind) const;
    virtual void on_after_load(const Individual* /*ind*/) {}

    static void relocate_pos(int* route, int from, int to);

    /* =========================================================== */
    /* Neighbourhood exploration */
    // ---- The DIFFERENCE point: neighbourhood exploration ----
    // Implement different version of neighbourhood exploration strategies
    virtual bool neighbourhood_explore(Individual* ind, const double& history_val) = 0;

    /* =========================================================== */
    /* Greedy search until local optimum */
    int greedy_moves_count = 0;
    std::vector<int> greedy_move_indices;
    void greedy_descent(Individual* ind);

    [[nodiscard]] bool perform_intra_move_greedy(const IntraGreedyFunc& move_func) const;
    [[nodiscard]] bool perform_inter_move_greedy(const InterGreedyFunc& move_func);
    // basic operators - neighbourhood size O(n^2)
    bool move1_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature); // if U is ahead of V, then move U to the behind of V; otherwise, move U to the ahead of V
    bool move1_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move2_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature);
    bool move2_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move3_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature);
    bool move3_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move4_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature);
    bool move4_inter_impro(int* route1, int* route2, int length1, int length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move5_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature);
    bool move5_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move6_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature);
    bool move6_inter_impro(int* route1, int* route2, int length1, int length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move7_intra_impro(int* route, int length, const AcceptanceFunc& accept_func, double temperature);
    bool move8_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);
    bool move9_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2, const AcceptanceFunc& accept_func, double temperature);

    friend std::ostream& operator<<(std::ostream& os, const Leader& leader);
};

#endif //LEADER_HPP
