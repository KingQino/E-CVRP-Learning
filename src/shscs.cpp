//
// Created by Codex on 24/02/2026.
//

#include "shscs.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace fs = std::filesystem;

Shscs::Shscs(const int seed, Case* instance, Preprocessor* preprocessor)
    : HeuristicInterface("SHSCS", seed, instance, preprocessor) {
    enable_logging = preprocessor->params.enable_logging;
    stop_criteria = preprocessor->params.stop_criteria;

    iter = 0L;
    iter_global = 0L;
    idle_iter = 0L;
    restart_idx = 0;

    current = nullptr;
    chain_candidate = std::make_unique<Individual>(instance, preprocessor);
    global_best = std::make_unique<Individual>(instance, preprocessor);
    global_best_upper_cost = std::numeric_limits<double>::max();
    low_opt_trigger_margin = preprocessor->params.low_opt_trigger_margin;
    history_length = std::max(1, preprocessor->params.history_length);
    history_list = std::vector<double>(history_length);
    history_noise = std::uniform_real_distribution(preprocessor->params.noise_lb, preprocessor->params.noise_ub);

    initializer = new Initializer(random_engine, instance, preprocessor);
    leader = new LeaderSequential(random_engine, instance, preprocessor);
    follower = new Follower(instance, preprocessor);
}

Shscs::~Shscs() {
    delete initializer;
    delete leader;
    delete follower;
    delete current;
}

void Shscs::initialize_heuristic() {
    delete current;
    ++restart_idx;

    std::vector<std::vector<int>> routes = initializer->routes_constructor_with_split();
    current = new Individual(instance, preprocessor, routes, instance->compute_total_distance(routes),
        instance->compute_demand_sum_per_route(routes));
    routes.clear();
    routes.shrink_to_fit();

    leader->greedy_descent(current);
    follower->run(current);

    global_best_upper_cost = std::min(global_best_upper_cost, current->upper_cost);
    if (current->lower_cost < global_best->lower_cost) {
        *global_best = *current;
    }

    for (long i = 0; i < history_length; ++i) {
        history_list[i] = current->upper_cost * history_noise(random_engine);
    }

    iter = 0L;
    idle_iter = 0L;
    leader->reset_chain_length();

    if (enable_logging) {
        // Restart marker row: iter=0 and current incumbent after initialization.
        flush_row_into_evol_log();
    }
}

bool Shscs::run_chain_exploration(const double history_cost) {
    const double incumbent_upper = current->upper_cost;
    const int chain_length = leader->next_chain_length();

    leader->start_chain(current);

    bool has_chain_candidate = false;
    double best_chain_upper = std::numeric_limits<double>::infinity();

    for (int step = 0; step < chain_length; ++step) {
        const bool has_moved = leader->apply_random_operator_step();
        if (!has_moved) {
            continue; // failed operator also consumes one chain step
        }

        const double candidate_upper = leader->working_upper_cost();
        if (!has_chain_candidate || candidate_upper < best_chain_upper - EPSILON) {
            leader->export_working_individual(chain_candidate.get());
            best_chain_upper = candidate_upper;
            has_chain_candidate = true;
        }
    }

    if (!has_chain_candidate) {
        return false;
    }

    const bool accepted = (best_chain_upper < history_cost) || (best_chain_upper < incumbent_upper - EPSILON);
    if (!accepted) {
        return false;
    }

    *current = *chain_candidate;
    if (current->upper_cost < incumbent_upper - EPSILON) {
        leader->reset_chain_length();
    }

    global_best_upper_cost = std::min(global_best_upper_cost, current->upper_cost);
    if (current->upper_cost < global_best_upper_cost * low_opt_trigger_margin) {
        follower->run(current);

        if (current->lower_cost < global_best->lower_cost) {
            *global_best = *current;
        }
    }

    return true;
}

void Shscs::run_heuristic() {
    bool within_budget;
    const bool need_iteration_duration = (stop_criteria == 1) || enable_logging;

    do {
        const double current_cost = current->upper_cost;
        const long hist_idx = iter % history_length;
        const double history_cost = history_list[hist_idx];
        run_chain_exploration(history_cost);

        const double candidate_cost = current->upper_cost;
        idle_iter = candidate_cost >= current_cost ? idle_iter + 1L : 0L;
        history_list[hist_idx] = std::min(candidate_cost, history_cost);

        ++iter;
        ++iter_global;

        if (need_iteration_duration) {
            duration = std::chrono::high_resolution_clock::now() - start;
        }

        if (enable_logging) {
            if (iter % 10'000L == 0L) {
                // log every 10K iterations
                flush_row_into_evol_log();
            }
        }

        within_budget = stop_criteria == 0 ? !stop_criteria_max_evals() : !stop_criteria_max_exec_time(duration);
    } while ((iter < 100'000L || idle_iter < iter / 50) && within_budget);
}

double Shscs::run() {
    start = std::chrono::high_resolution_clock::now();
    duration = std::chrono::duration<double>::zero();
    iter_global = 0L;
    restart_idx = 0;

    if (enable_logging) {
        open_log_for_evolution();
    }

    switch (stop_criteria) {
        case 0:
            while (!stop_criteria_max_evals()) {
                initialize_heuristic();
                run_heuristic();
            }
            break;
        case 1:
            while (!stop_criteria_max_exec_time(duration)) {
                initialize_heuristic();
                run_heuristic();
                duration = std::chrono::high_resolution_clock::now() - start;
            }
            break;
        default:
            std::cerr << "Invalid stop criteria option!" << std::endl;
            break;
    }

    if (preprocessor->params.enable_final_refinement) {
        follower->refine(global_best.get());
    } else {
        follower->run_with_variables(global_best.get());
    }

    if (enable_logging) {
        flush_row_into_evol_log();
        close_log_for_evolution();
        save_log_for_solution();
        save_log_for_profile();
    }

    return global_best->lower_cost;
}

void Shscs::open_log_for_evolution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const std::string file_name = "evols." + instance->instance_name_ + ".csv";
    log_evolution.open(directory / file_name);
    log_evolution << "restart,iter_global,iters,global_best,current_upper,evals,time\n";
}

void Shscs::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.clear();
    log_evolution.close();
}

void Shscs::flush_row_into_evol_log() {
    oss_row_evol << restart_idx << "," << iter_global << "," << iter << ",";

    if (global_best->lower_cost > 1e6) {
        oss_row_evol << std::scientific << std::setprecision(3) << global_best->lower_cost;
    } else {
        oss_row_evol << std::fixed << std::setprecision(3) << global_best->lower_cost;
    }
    oss_row_evol << std::defaultfloat << ",";

    if (current && current->upper_cost > 1e6) {
        oss_row_evol << std::scientific << std::setprecision(3) << current->upper_cost;
    } else if (current) {
        oss_row_evol << std::fixed << std::setprecision(3) << current->upper_cost;
    } else {
        oss_row_evol << "nan";
    }

    oss_row_evol << ","
                 << std::fixed << std::setprecision(2)
                 << instance->get_evals() << ","
                 << duration.count()
                 << "\n";
}

void Shscs::save_log_for_solution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const std::string file_name = "solution." + instance->instance_name_ + ".txt";
    log_solution.open(directory / file_name);
    log_solution << std::fixed << std::setprecision(5) << global_best->lower_cost << std::endl;
    for (int i = 0; i < follower->num_routes; ++i) {
        for (int j = 0; j < follower->lower_num_nodes_per_route[i]; ++j) {
            log_solution << follower->lower_routes[i][j] << ",";
        }
        log_solution << std::endl;
    }
    log_solution.close();
}

void Shscs::save_log_for_profile() const {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const std::string file_name = "profile." + instance->instance_name_ + ".txt";
    std::ofstream log_profile(directory / file_name);

    log_profile << "shscs_profile\n";
    log_profile << "restart_count=" << restart_idx << "\n";
    log_profile << "iter_global=" << iter_global << "\n";
    log_profile << "best_upper_cost=" << std::fixed << std::setprecision(6) << global_best_upper_cost << "\n";
    log_profile << "best_lower_cost=" << std::fixed << std::setprecision(6) << global_best->lower_cost << "\n";
    log_profile << "\n";

    leader->write_operator_profile(log_profile);
    log_profile.close();
}
