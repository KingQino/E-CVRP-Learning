//
// Created by Yinghao Qin on 08/06/2025.
//

#ifndef PARAMETERS_HPP
#define PARAMETERS_HPP

#include<iostream>
#include<string>

using namespace std;

enum class Algorithm { CBMA, LAHC, SHSCS, BASINSEARCH, TWOSTAGEALNS };

struct Parameters {
    // Running parameters
    string k_data_path;         // Path to the data directory
    string k_stats_path;        // Path to the statistics directory
    Algorithm algorithm;        // Algorithm name
    string instance;            // Problem instance name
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
    double basin_history_destroy_rand_factor; // BasinSearch: history destroy bias
    double basin_repair_rand_factor;    // BasinSearch: randomized regret repair factor
    int basin_idle_limit;               // BasinSearch: exploration idle limit per cycle
    int basin_num_candidates;           // BasinSearch: number of promising basin candidates returned per cycle
    double basin_guided_restart_probability; // BasinSearch: deprecated compatibility knob; guided restart is disabled in the current framework
    double basin_diversity_threshold;   // BasinSearch: maximum edge-overlap similarity allowed to skip incumbent basin

    // TwoStageALNS parameters
    double tsa_start_deviation;         // TwoStageALNS: initial record-deviation acceptance gap
    double tsa_decay;                   // TwoStageALNS: adaptive weight decay
    double tsa_score_accepted;          // TwoStageALNS: score for accepted solution
    double tsa_score_improved;          // TwoStageALNS: score for improving solution
    double tsa_score_global_best;       // TwoStageALNS: score for new best upper solution
    double tsa_min_destroy_ratio;       // TwoStageALNS: minimum relative destroy size
    double tsa_max_destroy_ratio;       // TwoStageALNS: maximum relative destroy size
    int tsa_min_destroy_abs;            // TwoStageALNS: minimum absolute destroy size
    int tsa_max_destroy_abs;            // TwoStageALNS: maximum absolute destroy size
    double tsa_geo_destroy_rand_factor; // TwoStageALNS: geo destroy bias
    double tsa_history_destroy_rand_factor; // TwoStageALNS: history destroy bias
    double tsa_repair_rand_factor;      // TwoStageALNS: randomized regret repair factor
    bool tsa_random_seed_customers;     // TwoStageALNS: use randomized seed customers in greedy sequential initialization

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
        basin_history_destroy_rand_factor = 5.0;
        basin_repair_rand_factor = 1.5;
        basin_idle_limit = 50;
        basin_num_candidates = 5;
        basin_guided_restart_probability = 0.0;
        basin_diversity_threshold = 0.85;

        tsa_start_deviation = 0.0167;
        tsa_decay = 0.99;
        tsa_score_accepted = 2.0;
        tsa_score_improved = 4.0;
        tsa_score_global_best = 10.0;
        tsa_min_destroy_ratio = 0.10;
        tsa_max_destroy_ratio = 0.40;
        tsa_min_destroy_abs = 5;
        tsa_max_destroy_abs = 150;
        tsa_geo_destroy_rand_factor = 5.0;
        tsa_history_destroy_rand_factor = 5.0;
        tsa_repair_rand_factor = 1.5;
        tsa_random_seed_customers = true;
    }
};

#endif //PARAMETERS_HPP
