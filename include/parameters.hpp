//
// Created by Yinghao Qin on 08/06/2025.
//

#ifndef PARAMETERS_HPP
#define PARAMETERS_HPP

#include<iostream>
#include<string>

using namespace std;

enum class Algorithm { CBMA, LAHC, SHSCS };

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

    // Hyper-heuristic parameters (for LAHC / LeaderSingle)
    int hh_mode;                        // 0: uniform random, 1: Q-learning
    double ql_alpha;                    // Q-learning learning rate
    double ql_gamma;                    // Q-learning discount factor
    double ql_eps_init;                 // epsilon-greedy initial epsilon
    double ql_eps_min;                  // epsilon-greedy minimum epsilon
    double ql_eps_decay;                // epsilon decay per step
    int ql_window;                      // rolling window size for success-rate state feature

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

        hh_mode = 0;
        ql_alpha = 0.10;
        ql_gamma = 0.95;
        ql_eps_init = 0.20;
        ql_eps_min = 0.02;
        ql_eps_decay = 0.99995;
        ql_window = 200;
    }
};

#endif //PARAMETERS_HPP
