//
// Created by Yinghao Qin on 08/06/2025.
//

#include "command_line.hpp"
#include <stdexcept>
#include <unistd.h>   // realpath
#include <filesystem>
#include <iostream>
#include <cstdlib>
#include <algorithm>

namespace fs = std::filesystem;

CommandLine::CommandLine(const int argc, char* argv[]) {
    try {
        const fs::path exec_path = fs::canonical(argv[0]);  // get the absolute path of the executable
        const fs::path project_root = exec_path.parent_path().parent_path();  // assume the project root is two levels up

        arguments["root_path"] = project_root.string();
    } catch (const fs::filesystem_error& e) {
        std::cerr << "Error resolving path: " << e.what() << '\n';
        std::exit(1);
    }

    for (int i = 1; i < argc; i += 2) {
        if (i + 1 < argc) { // Ensure there's a value after the key
            std::string key = argv[i];
            const std::string value = argv[i + 1];

            // Remove leading '-' or '--' if present
            if (key[0] == '-') key.erase(0, 1);
            if (key[0] == '-') key.erase(0, 1);

            arguments[key] = value;
        } else {
            std::cerr << "Warning: Missing value for argument '" << argv[i] << "'" << std::endl;
        }
    }

    if (arguments.count("help") || arguments.count("h")) {
        display_help();
        std::exit(0);
    }
}

void CommandLine::parse_parameters(Parameters& params) const {
    try {
        params.k_data_path = (fs::path(get_string("root_path", "..")) / "data").string();
        params.k_stats_path = (fs::path(get_string("root_path", "..")) / "stats").string();
        params.algorithm = string_to_algorithm(get_string("alg", "Lahc"));
        params.instance = get_string("ins", params.instance);
        params.enable_logging = get_bool("log", params.enable_logging);
        params.stop_criteria = get_int("stp", params.stop_criteria);
        params.enable_multithreading = get_bool("mth", params.enable_multithreading);
        params.activate_exp_mode = get_bool("exp", params.activate_exp_mode);
        params.enable_final_refinement = get_bool("refine", params.enable_final_refinement);
        params.seed = get_int("seed", params.seed);
        params.history_length = get_int("his_len", params.history_length);
        params.max_attempts = get_int("max_attempts", params.max_attempts);
        params.low_opt_trigger_margin = get_double("low_margin", params.low_opt_trigger_margin);
        params.noise_lb = get_double("noise_lb", params.noise_lb);
        params.noise_ub = get_double("noise_ub", params.noise_ub);
        params.max_chain_length = get_int("max_chain_len", params.max_chain_length);
        params.bma_population_size = get_int("bma_pop", params.bma_population_size);
        params.bma_elite_ratio = get_double("bma_elite", params.bma_elite_ratio);
        params.bma_survival_ratio = get_double("bma_survive", params.bma_survival_ratio);
        params.bma_immigrant_ratio = get_double("bma_imm", params.bma_immigrant_ratio);
        params.bma_elite_immigrant_ratio = get_double("bma_elite_imm", params.bma_elite_immigrant_ratio);
        params.bma_mutation_rate = get_double("bma_mut", params.bma_mutation_rate);
        params.bma_local_search_coverage_factor = get_double("bma_cov", params.bma_local_search_coverage_factor);
        params.bma_deep_intensify_ratio = get_double("bma_deep", params.bma_deep_intensify_ratio);
        params.bma_local_search_idle_min = get_int("bma_idle_min", params.bma_local_search_idle_min);
        params.bma_local_search_idle_max = get_int("bma_idle_max", params.bma_local_search_idle_max);
        params.basin_start_deviation = get_double("basin_start_dev", params.basin_start_deviation);
        params.basin_decay = get_double("basin_decay", params.basin_decay);
        params.basin_score_accepted = get_double("basin_score_acc", params.basin_score_accepted);
        params.basin_score_improved = get_double("basin_score_imp", params.basin_score_improved);
        params.basin_score_global_best = get_double("basin_score_best", params.basin_score_global_best);
        params.basin_min_destroy_ratio = get_double("basin_min_destroy_ratio", params.basin_min_destroy_ratio);
        params.basin_max_destroy_ratio = get_double("basin_max_destroy_ratio", params.basin_max_destroy_ratio);
        params.basin_min_destroy_abs = get_int("basin_min_destroy_abs", params.basin_min_destroy_abs);
        params.basin_max_destroy_abs = get_int("basin_max_destroy_abs", params.basin_max_destroy_abs);
        params.basin_geo_destroy_rand_factor = get_double("basin_geo_bias", params.basin_geo_destroy_rand_factor);
        params.basin_history_destroy_rand_factor = get_double("basin_hist_bias", params.basin_history_destroy_rand_factor);
        params.basin_repair_rand_factor = get_double("basin_repair_bias", params.basin_repair_rand_factor);
        params.basin_idle_limit = get_int("basin_idle", params.basin_idle_limit);
        params.basin_num_candidates = get_int("basin_candidates", params.basin_num_candidates);
        params.basin_guided_restart_probability = get_double("basin_guided_prob", params.basin_guided_restart_probability);
        params.basin_diversity_threshold = get_double("basin_diversity", params.basin_diversity_threshold);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        display_help();
        std::exit(1);
    }

    std::cout << "[INFO] Default data path: " << params.k_data_path << "\n";
    std::cout << "[INFO] Default stats path: " << params.k_stats_path << "\n";
}

// Display help message
void CommandLine::display_help() {
    std::cout << "--------------------------------------------------- Parameters Instruction  ---------------------------------------------------" << std::endl;
    std::cout << "Usage: ./Run [options]\n"
              << "Options:\n"
              << "  -alg [enum]                  : Algorithm name (e.g., Bma, Lahc, Shscs, BasinSearch, TwoStageAlns)\n"
              << "  -ins [filename]              : Problem instance filename\n"
              << "  -log [0|1]                   : Enable logging (default: 0)\n"
              << "  -stp [0|1]                   : Stopping criteria, 0: max-evals, 1: max-time (default: 0)\n"
              << "  -mth [0|1]                   : Enable multi-threading (default: 1)\n"
              << "  -exp [0|1]                   : Activate experimental mode (default: 0)\n"
              << "  -refine [0|1]                : Enable final follower refinement (default: 1)\n"
              << "  -seed [int]                  : Random seed (default: 0)\n"
              << "  -his_len [int]               : LAHC history length (ignored by SHSCS) (default: 5723)\n"
              << "  -max_attempts [int]          : LAHC max attempts for LeaderSingle (ignored by SHSCS) (default: 60)\n"
              << "  -low_margin [double]         : BMA/LAHC/SHSCS upper-cost margin to trigger follower optimisation, >= 1.0 (default: 1.05)\n"
              << "  -noise_lb [double]           : LAHC history-noise lower bound (ignored by SHSCS) (default: 0.95)\n"
              << "  -noise_ub [double]           : LAHC history-noise upper bound (ignored by SHSCS) (default: 1.05)\n"
              << "  -max_chain_len [int]         : SHSCS maximum Luby chain length (LeaderSequential) (default: 1024)\n"
              << "  -bma_pop [int]               : BMA population size (default: 100)\n"
              << "  -bma_elite [double]          : BMA elite ratio for chromosome pool (default: 0.20)\n"
              << "  -bma_survive [double]        : BMA survivor ratio copied into next generation (default: 0.10)\n"
              << "  -bma_imm [double]            : BMA immigrant ratio (default: 0.20)\n"
              << "  -bma_elite_imm [double]      : BMA elite x immigrant offspring ratio (default: 0.40)\n"
              << "  -bma_mut [double]            : BMA mutation probability per child (default: 0.20)\n"
              << "  -bma_cov [double]            : BMA deep-search stagnation coverage factor (default: 1.50)\n"
              << "  -bma_deep [double]           : BMA fraction of population receiving deep intensification (default: 0.30)\n"
              << "  -bma_idle_min [int]          : BMA minimum failed-sweep limit in deep intensification (default: 4)\n"
              << "  -bma_idle_max [int]          : BMA maximum failed-sweep limit in deep intensification (default: 40)\n"
              << "  -basin_start_dev [double]    : BasinSearch initial record-deviation gap (default: 0.0167)\n"
              << "  -basin_decay [double]        : BasinSearch adaptive-weight decay (default: 0.99)\n"
              << "  -basin_score_acc [double]    : BasinSearch score for accepted solutions (default: 2.0)\n"
              << "  -basin_score_imp [double]    : BasinSearch score for improving solutions (default: 4.0)\n"
              << "  -basin_score_best [double]   : BasinSearch score for new best upper solutions (default: 10.0)\n"
              << "  -basin_min_destroy_ratio [double] : BasinSearch minimum relative destroy size (default: 0.10)\n"
              << "  -basin_max_destroy_ratio [double] : BasinSearch maximum relative destroy size (default: 0.40)\n"
              << "  -basin_min_destroy_abs [int] : BasinSearch minimum absolute destroy size (default: 10)\n"
              << "  -basin_max_destroy_abs [int] : BasinSearch maximum absolute destroy size (default: 50)\n"
              << "  -basin_geo_bias [double]     : BasinSearch geo destroy bias (default: 5.0)\n"
              << "  -basin_hist_bias [double]    : BasinSearch history destroy bias (default: 5.0)\n"
              << "  -basin_repair_bias [double]  : BasinSearch randomized regret factor (default: 1.5)\n"
              << "  -basin_idle [int]            : BasinSearch exploration idle limit per cycle (default: 50)\n"
              << "  -basin_candidates [int]      : BasinSearch promising basin candidates returned per cycle (default: 5)\n"
              << "  -basin_guided_prob [double]  : BasinSearch deprecated compatibility flag; guided restart is ignored (default: 0.00)\n"
              << "  -basin_diversity [double]    : BasinSearch maximum incumbent similarity before diversity rejection (default: 0.85)\n";
    std::cout << "-------------------------------------------------------------------------------------------------------------------------------" << std::endl;
}

int CommandLine::get_int(const std::string& key, const int default_value) const {
    if (const auto it = arguments.find(key); it != arguments.end()) {
        try {
            return std::stoi(it->second);
        } catch (const std::exception&) {
            std::cerr << "Error: Invalid integer value for argument '" << key << "'. Using default: " << default_value << std::endl;
        }
    }
    return default_value;
}

double CommandLine::get_double(const std::string& key, const double default_value) const {
    if (const auto it = arguments.find(key); it != arguments.end()) {
        try {
            return std::stod(it->second);
        } catch (const std::exception&) {
            std::cerr << "Error: Invalid double value for argument '" << key << "'. Using default: " << default_value << std::endl;
        }
    }
    return default_value;
}

std::string CommandLine::get_string(const std::string& key, const std::string& default_value) const {
    const auto it = arguments.find(key);
    return (it != arguments.end()) ? it->second : default_value;
}

bool CommandLine::get_bool(const std::string& key, const bool default_value) const {
    if (const auto it = arguments.find(key); it != arguments.end()) {
        const std::string val = it->second;
        return (val == "1" || val == "true" || val == "yes");
    }
    return default_value;
}

void CommandLine::print_arguments() const {
    std::cout << "Parsed Command-Line Arguments:\n";
    for (const auto& [key, value] : arguments) {
        std::cout << "  " << key << " = " << value << std::endl;
    }
}

std::string CommandLine::to_lowercase(const std::string &str) {
    std::string lower_str = str;
    std::transform(lower_str.begin(), lower_str.end(), lower_str.begin(), ::tolower);
    return lower_str;
}

Algorithm CommandLine::string_to_algorithm(const std::string& algo_str) {
    const std::string lower_algo = to_lowercase(algo_str);

    if (lower_algo == "bma" || lower_algo == "cbma") return Algorithm::BMA;
    if (lower_algo == "lahc") return Algorithm::LAHC;
    if (lower_algo == "shscs") return Algorithm::SHSCS;
    if (lower_algo == "basinsearch" || lower_algo == "basin_search") return Algorithm::BASINSEARCH;
    if (lower_algo == "twostagealns" || lower_algo == "two_stage_alns") return Algorithm::TWOSTAGEALNS;

    std::cerr << "Warning: Unknown algorithm '" << algo_str << "', defaulting to Lahc.\n";
    return Algorithm::LAHC; // Default to Lahc if input is invalid
}
