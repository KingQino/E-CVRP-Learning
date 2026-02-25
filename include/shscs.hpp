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

#include <cstdint>
#include <memory>

class Shscs final : public HeuristicInterface, public StatsInterface {
public:
    bool enable_logging;                        // Whether to enable logging
    int stop_criteria;                          // Stop criteria for the algorithm

    long iter;                                  // Iteration counter within one restart phase
    long idle_iter;                             // Idle iteration counter (no incumbent replacement)

    Individual* current;                        // Current incumbent solution (upper-level)
    std::unique_ptr<Individual> chain_candidate;// Materialized intermediate solution for follower evaluation
    std::unique_ptr<Individual> global_best;    // Best lower-level solution found so far
    double best_upper_cost;                     // The best upper-level cost found so far
    double low_opt_trigger_margin;              // Parameter：The margin to trigger the lower-level optimisation, >= 1.0

    uint64_t luby_iter;                         // Luby index (1-based)
    int max_chain_length;                       // Maximum chain length cap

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

private:
    bool run_chain_exploration();

    static int luby_value_u64(uint64_t i) noexcept;
    [[nodiscard]] int next_luby_length();
    void reset_luby() noexcept;
};

#endif // SHSCS_HPP
