//
// Created by Yinghao Qin on 08/06/2025.
//

#ifndef PARAMETERS_HPP
#define PARAMETERS_HPP

#include<iostream>
#include<string>

using namespace std;

enum class Algorithm { CBMA, LAHC};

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
    int seed;                   // Random seed

    // Algorithm parameters
    int history_length;                 // LAHC: history length
    int max_attempts;                   // LAHC: max_attempts determines how many times the neighbourhood (random) will be explored
    double low_opt_trigger_margin;      // LAHC: The margin to trigger the lower-level optimisation, >= 1.0, \gamma in paper
    double noise_lb;                    // LAHC: The lower bound of noise range for history list value
    double noise_ub;                    // LAHC: The upper bound of noise range for history list value
    // Q-learning parameters
    double q_alpha;                     // LAHC: Q-learning learning rate
    double q_gamma;                     // LAHC: Q-learning discount factor
    double q_epsilon_start;             // LAHC: Q-learning epsilon-greedy parameter, initial value
    double q_epsilon_decay;             // LAHC: Decay rate for epsilon after each iteration or history length iterations
    double q_epsilon_min;               // LAHC: Minimum value for epsilon
    double q_stagnation_eps;            // LAHC: The boosting epsilon value when detecting stagnation

    // Constructor: Initializes default values
    Parameters() :
            algorithm(Algorithm::LAHC),
            instance("E-n22-k4.evrp"),
            enable_logging(false),
            stop_criteria(0),
            enable_multithreading(false),
            activate_exp_mode(false),
            seed(0) {

        history_length = 5'000;
        max_attempts = 200;
        low_opt_trigger_margin = 1.10;   // Relative cost margin (≥ 1.0) within which the candidate solution must fall to trigger lower-level optimization
        noise_lb = 0.95;
        noise_ub = 1.05;

        // Q-learning parameters
        q_alpha = 0.2;
        q_gamma = 0.95;
        q_epsilon_start = 0.4;
        q_epsilon_decay = 0.99;
        q_epsilon_min = 0.1;
        q_stagnation_eps = 0.5;
    }
};

#endif //PARAMETERS_HPP
