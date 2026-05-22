//
// Created by Yinghao Qin on 08/06/2025.
//

#ifndef PARAMETERS_HPP
#define PARAMETERS_HPP

#include<iostream>
#include<string>

enum class Algorithm { LAHC, SHSCS, BASINSEARCH, BASINSEARCHNOLAHC, TWOSTAGEALNS };

struct Parameters {
    // Running parameters
    std::string k_data_path;         // Path to the data directory
    std::string k_stats_path;        // Path to the statistics directory
    Algorithm algorithm;        // Algorithm name
    std::string instance;            // Problem instance name
    bool enable_logging;        // Enable logging
    int stop_criteria;          // Stopping criteria (e.g., max evaluations used)
    bool enable_multithreading; // Enable multi-threading
    bool activate_exp_mode;     // Activate experimental mode (default: false)
    bool enable_final_refinement; // Enable final follower refinement (default: true)
    int seed;                   // Random seed

    // LAHC parameters (LAHC uses LeaderSingle only)
    int history_length;                 // LAHC: history length
    int max_attempts;                   // LAHC: max_attempts determines how many times the neighbourhood (random) will be explored
    double low_opt_trigger_margin;      // LAHC/SHSCS: margin to trigger lower-level optimisation, >= 1.0
    double noise_lb;                    // LAHC: The lower bound of noise range for history list value
    double noise_ub;                    // LAHC: The upper bound of noise range for history list value
    int max_chain_length;               // SHSCS: Maximum chain length for Luby sequence

    // BasinSearch parameters
    double basin_start_deviation;       // BasinSearch: initial record-deviation acceptance gap
    double basin_decay;                 // BasinSearch: adaptive weight decay
    double basin_score_accepted;        // BasinSearch: score for accepted solution
    double basin_score_improved;        // BasinSearch: score for improving solution
    double basin_score_global_best;     // BasinSearch: score for new best upper solution
    double basin_min_destroy_ratio;     // BasinSearch: minimum relative destroy size
    double basin_max_destroy_ratio;     // BasinSearch: maximum relative destroy size
    int basin_min_destroy_abs;          // BasinSearch: minimum absolute destroy size
    int basin_max_destroy_abs;          // BasinSearch: maximum absolute destroy size
    double basin_geo_destroy_rand_factor;     // BasinSearch: geo destroy bias
    double basin_repair_rand_factor;    // BasinSearch: randomized regret repair factor
    int basin_idle_limit;               // BasinSearch: exploration idle limit per cycle
    int basin_num_candidates;           // BasinSearch: number of promising basin candidates returned per cycle
    double basin_guided_restart_probability; // BasinSearch: deprecated compatibility knob; guided restart is disabled in the current framework
    double basin_diversity_threshold;   // BasinSearch: maximum edge-overlap similarity allowed to skip incumbent basin

    // TwoStageAlns parameters
    int two_stage_random_seed;           // TwoStageAlns: optional single-run random seed override, disabled when < 0
    double two_stage_start_deviation;    // TwoStageAlns: initial record-deviation acceptance gap
    double two_stage_decay;              // TwoStageAlns: adaptive weight decay
    double two_stage_score_accepted;     // TwoStageAlns: score for accepted solution
    double two_stage_score_improved;     // TwoStageAlns: score for improving solution
    double two_stage_score_global_best;  // TwoStageAlns: score for new best upper solution
    double two_stage_min_destroy_ratio;  // TwoStageAlns: minimum relative destroy size
    double two_stage_max_destroy_ratio;  // TwoStageAlns: maximum relative destroy size
    int two_stage_min_destroy_abs;       // TwoStageAlns: minimum absolute destroy size
    int two_stage_max_destroy_abs;       // TwoStageAlns: maximum absolute destroy size
    double two_stage_geo_destroy_rand_factor;     // TwoStageAlns: geo destroy bias
    double two_stage_history_destroy_rand_factor; // TwoStageAlns: history destroy bias
    double two_stage_repair_rand_factor;          // TwoStageAlns: randomized regret repair factor

    // Constructor: Initializes default values
    Parameters() :
            algorithm(Algorithm::LAHC),
            instance("E-n22-k4.evrp"),
            enable_logging(false),
            stop_criteria(0),
            enable_multithreading(false),
            activate_exp_mode(false),
            enable_final_refinement(true),
            seed(0) {

        history_length = 5'723;
        max_attempts = 60;
        low_opt_trigger_margin = 1.05;   // Relative cost margin (≥ 1.0) within which the candidate solution must fall to trigger lower-level optimisation
        noise_lb = 0.95;
        noise_ub = 1.05;
        max_chain_length = 1024;

        basin_start_deviation = 0.0167;
        basin_decay = 0.99;
        basin_score_accepted = 2.0;
        basin_score_improved = 4.0;
        basin_score_global_best = 10.0;
        basin_min_destroy_ratio = 0.10;
        basin_max_destroy_ratio = 0.40;
        basin_min_destroy_abs = 10;
        basin_max_destroy_abs = 180;
        basin_geo_destroy_rand_factor = 5.0;
        basin_repair_rand_factor = 1.5;
        basin_idle_limit = 50;
        basin_num_candidates = 5;
        basin_guided_restart_probability = 0.0;
        basin_diversity_threshold = 0.85;

        two_stage_random_seed = -1;
        two_stage_start_deviation = 0.0167;
        two_stage_decay = 0.99;
        two_stage_score_accepted = 2.0;
        two_stage_score_improved = 4.0;
        two_stage_score_global_best = 10.0;
        two_stage_min_destroy_ratio = 0.10;
        two_stage_max_destroy_ratio = 0.40;
        two_stage_min_destroy_abs = 5;
        two_stage_max_destroy_abs = 150;
        two_stage_geo_destroy_rand_factor = 5.0;
        two_stage_history_destroy_rand_factor = 5.0;
        two_stage_repair_rand_factor = 1.5;
    }
};

#endif //PARAMETERS_HPP
