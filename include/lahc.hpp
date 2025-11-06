//
// Created by Yinghao Qin on 09/06/2025.
//

#ifndef LAHC_HPP
#define LAHC_HPP

#include "case.hpp"
#include "initializer.hpp"
#include "leader_lahc.hpp"
#include "follower.hpp"
#include "individual.hpp"
#include "heuristic_interface.hpp"
#include "stats_interface.hpp"
#include <deque>

using namespace std;

class FixedWindowDeque {
public:
    explicit FixedWindowDeque(const size_t w) : w_size(w), sum(0.0) {}

    void push(const double val) {
        window.push_back(val);
        sum += val;
        if (window.size() > w_size) {
            sum -= window.front();
            window.pop_front();
        }
    }

    [[nodiscard]] double average() const {
        return window.empty() ? 0.0 : sum / static_cast<double>(window.size());
    }

    void clear() {
        window.clear();
        sum = 0.0;
    }

private:
    size_t w_size;
    std::deque<double> window;
    double sum;
};

class Lahc final : public HeuristicInterface, public StatsInterface {
public:
    bool enable_logging;                        // Whether to enable logging
    int stop_criteria;                          // Stop criteria for the algorithm

    long iter;                                  // Iteration counter I
    long idle_iter;                             // Idle iteration counter
    long history_length;                        // Parameter：LAHC history length Lh
    double num_successful_moves_per_history;    // the number of algorithm moves per history length iteration
    double ratio_successful_moves;              // the ratio of successful moves per history length iteration
    double low_opt_trigger_threshold;           // Parameter：The threshold to trigger the lower-level optimisation，in [0.0, 1.0]
    double low_opt_trigger_margin;              // Parameter：The margin to trigger the lower-level optimisation, >= 1.0
    vector<double> history_list;                // Lahc history list L, it holds the objetive values
    Indicators history_list_metrics;            // The statistical info of the history list
    Individual* current;                        // Current solution s
    double best_upper_cost;                     // The best upper-level cost found so far
    std::unique_ptr<Individual> global_best;    // Global best solution found so far
    std::uniform_real_distribution<> history_noise; // history list initialisation noise
    int restart_idx;                            // Restart count for the heuristic

    // ============================= Learning mechanism =============================
    enum class Progress : uint8_t {
        P0 = 0, // Worsening
        P1,     // Stagnating
        P2      // Improvement
    };
    enum class Activity : uint8_t {
        A0 = 0, // Low Activity, <= 20%
        A1,     // Medium Activity, <= 50%
        A2,     // High Activity, <= 80%
        A3      // Very High Activity, > 80%
    };

    static constexpr int kNumStates = 12;   // 3 progress × 4 activity
    static constexpr int kNumActions = 8;   // number of operators / actions
    double q_table[kNumStates][kNumActions] = {{0.0}};
    double q_alpha = 0.2;    // learning rate
    double q_gamma = 0.95;   // discount
    double q_epsilon = 0.4;  // epsilon-greedy

    int prev_state = -1;
    int prev_action = -1;

    FixedWindowDeque recent_surrogate_deltas = FixedWindowDeque(50); // recent surrogate objective deltas for progress axis

    // ==============================================================================

    Initializer* initializer;
    LeaderLahc* leader;
    Follower* follower;

    Lahc(int seed, Case *instance, Preprocessor* preprocessor);
    ~Lahc() override;
    double run() override;
    void initialize_heuristic() override;
    void run_heuristic() override;
    void open_log_for_evolution() override;
    void close_log_for_evolution() override;
    void flush_row_into_evol_log() override;
    void save_log_for_solution() override;

    int select_action(int state);
    void update_q(int s, int a, double reward, int s_next);
    void save_q_table(int restart_idx, long iter) const;


    static inline Progress classify_progress(const double delta) {
        if (delta < 0.0)       return Progress::P0;
        if (delta <= 1e-4)     return Progress::P1;
        return Progress::P2;
    }
    static inline Activity classify_activity(const double a) {
        if (a <= 0.2)          return Activity::A0;
        if (a <= 0.5)          return Activity::A1;
        if (a <= 0.8)          return Activity::A2;
        return Activity::A3;
    }
    static inline int to_state_index(Progress p, Activity a) {
        const int pi = static_cast<int>(p);  // 0..2
        const int ai = static_cast<int>(a);  // 0..3
        return pi * 4 + ai;                  // 0..11
    }

};

#endif //LAHC_HPP
