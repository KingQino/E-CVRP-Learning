//
// Created by Yinghao Qin on 09/06/2025.
//

#ifndef LAHC_HPP
#define LAHC_HPP

#include "case.hpp"
#include "initializer.hpp"
#include "leader_single.hpp"
#include "leader_migrating.hpp"
#include "leader_sequential.hpp"
#include "follower.hpp"
#include "individual.hpp"
#include "heuristic_interface.hpp"
#include "stats_interface.hpp"

using namespace std;

class Lahc final : public HeuristicInterface, public StatsInterface {
public:
    bool enable_logging;                        // Whether to enable logging
    int stop_criteria;                          // Stop criteria for the algorithm

    long iter;                                  // Iteration counter within one restart
    long iter_global;                           // Global iteration counter across all restarts
    long idle_iter;                             // Idle iteration counter
    long history_length;                        // Parameter：LAHC history length Lh
    double num_successful_moves_per_history;    // the number of algorithm moves per history length iteration
    double ratio_successful_moves;              // the ratio of successful moves per history length iteration
    double low_opt_trigger_margin;              // Parameter：The margin to trigger the lower-level optimisation, >= 1.0
    vector<double> history_list;                // Lahc history list L, it holds the objetive values
    Indicators history_list_metrics;            // The statistical info of the history list
    Individual* current;                        // Current solution s
    double global_best_upper_cost;              // The best upper-level cost found so far
    std::unique_ptr<Individual> global_best;    // Global best solution found so far
    std::uniform_real_distribution<> history_noise; // history list initialisation noise
    std::uniform_real_distribution<> perturb_history_noise;
    int restart_idx;                            // Current restart index (1-based for logging)

    // calculated monitoring indicators
    long no_full_impro_win_restart;             // Consecutive history windows without a global_best improvement in the current restart
    long no_upper_impro_win_restart;            // Consecutive history windows without a restart-best upper-cost improvement
    double cv;                                  // std / mean within the current history cycle
    double drift;                               // mean/std drift relative to the previous cycle
    double score;                               // composite score derived from the monitoring indicators
    double std_ratio;                           // std(t) / std(t_0) within the current restart
    double history_std_baseline;                // The std in the first history cycle of the current restart
    double prev_history_mean;                   // The mean in the previous logged history cycle
    double prev_history_std;                    // The std in the previous logged history cycle
    bool is_global_best_improved_from_last_cycle; // Whether global_best improved since the last logged history boundary
    bool is_upper_best_improved_from_last_cycle; // Whether the restart-best upper cost improved since the last logged history boundary
    double restart_best_upper_cost;             // The best upper-level cost found within the current restart
    long light_cooldown_windows_remaining;      // Remaining history windows before light perturbation can trigger again
    long moderate_cooldown_windows_remaining;   // Remaining history windows before moderate perturbation can trigger again


    // Lightweight timing instrumentation (active when logging is enabled)
    double prof_leader_greedy_sec;
    double prof_leader_neigh_sec;
    double prof_follower_run_sec;
    double prof_follower_refine_sec;
    long prof_leader_neigh_calls;
    long prof_follower_run_calls;

    std::ofstream log_events;
    std::ostringstream oss_row_events;

    long light_trigger_count;
    long light_total_changed_routes;
    long light_total_target_changed_routes;
    long light_total_attempts;
    double light_total_upper_jump;
    double light_total_repair_gain;
    double light_total_refresh_fraction;
    long moderate_trigger_count;
    long moderate_total_changed_routes;
    long moderate_total_target_changed_routes;
    long moderate_total_attempts;
    double moderate_total_upper_jump;
    double moderate_total_repair_gain;
    double moderate_total_refresh_fraction;

    Initializer* initializer;
    LeaderMigrating* leader;
    Follower* follower;

    Lahc(int seed, Case *instance, Preprocessor* preprocessor);
    ~Lahc() override;
    double run() override;
    void initialize_heuristic() override;
    void restart_heuristic();
    bool should_use_elite_restart() const;
    void elite_restart_heuristic();
    void construct_random_split_solution();
    void reset_restart_state();
    void run_restart_greedy_descent();
    void initialize_restart_history_list();
    void run_restart_follower();
    void finish_restart_initialization();
    void run_heuristic() override;
    void open_log_for_evolution() override;
    void close_log_for_evolution() override;
    void flush_row_into_evol_log() override;
    void open_log_for_events();
    void close_log_for_events();
    void flush_row_into_events_log(const char* level,
                                   double pre_upper,
                                   double post_perturb_upper,
                                   double post_repair_upper,
                                   int changed_routes,
                                   int target_changed_routes,
                                   int attempts_used,
                                   double history_refresh_fraction,
                                   double refresh_center_upper,
                                   double post_refresh_history_min,
                                   double post_refresh_history_max,
                                   double post_refresh_history_std,
                                   double event_time_sec);
    void record_diversification_event(const char* level,
                                      double pre_upper,
                                      double post_perturb_upper,
                                      double post_repair_upper,
                                      int changed_routes,
                                      int target_changed_routes,
                                      int attempts_used,
                                      double history_refresh_fraction);
    void record_light_diversification_event(double pre_upper,
                                            double post_perturb_upper,
                                            double post_repair_upper,
                                            double history_refresh_fraction);
    void record_moderate_diversification_event(double pre_upper,
                                               double post_perturb_upper,
                                               double post_repair_upper,
                                               double history_refresh_fraction);
    void save_log_for_solution() override;
    void save_log_for_profile() const;
    void save_log_for_history_list() const;
    void reset_history_list_fraction(double fraction);

};

#endif //LAHC_HPP
