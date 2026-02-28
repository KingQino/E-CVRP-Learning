//
// Created by Codex on 24/02/2026.
//

#ifndef SHSCS_HPP
#define SHSCS_HPP

#include "case.hpp"
#include "initializer.hpp"
#include "leader_sequential.hpp"
#include "follower.hpp"
#include "individual.hpp"
#include "heuristic_interface.hpp"
#include "stats_interface.hpp"

#include <memory>
#include <vector>

class Shscs final : public HeuristicInterface, public StatsInterface {
public:
    bool enable_logging;                        // Whether to enable logging
    int stop_criteria;                          // Stop criteria for the algorithm

    long iter;                                  // Iteration counter within one restart phase
    long iter_global;                           // Global iteration counter across all restarts
    long idle_iter;                             // Idle iteration counter (no incumbent replacement)
    int restart_idx;                            // Current restart index (1-based for logging)

    Individual* current;                        // Current incumbent solution (upper-level)
    std::unique_ptr<Individual> chain_candidate;// Materialized intermediate solution for follower evaluation
    std::unique_ptr<Individual> global_best;    // Best lower-level solution found so far
    double global_best_upper_cost;              // The best upper-level cost found so far
    double low_opt_trigger_margin;              // Parameter：The margin to trigger the lower-level optimisation, >= 1.0
    long history_length;                        // Parameter: LAHC history length for chain-level acceptance
    std::vector<double> history_list;           // History list used by chain-level LAHC acceptance
    std::uniform_real_distribution<> history_noise; // History list initialization noise

    Initializer* initializer;
    LeaderSequential* leader;
    Follower* follower;

    Shscs(int seed, Case* instance, Preprocessor* preprocessor);
    ~Shscs() override;

    double run() override;
    void initialize_heuristic() override;
    void run_heuristic() override;

    void open_log_for_evolution() override;
    void close_log_for_evolution() override;
    void flush_row_into_evol_log() override;
    void save_log_for_solution() override;
    void save_log_for_profile() const;

private:
    bool run_chain_exploration(double history_cost);
};

#endif // SHSCS_HPP
