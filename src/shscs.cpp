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
    idle_iter = 0L;

    current = nullptr;
    chain_candidate = std::make_unique<Individual>(instance, preprocessor);
    global_best = std::make_unique<Individual>(instance, preprocessor);
    luby_iter = 1U;
    max_chain_length = std::max(1, preprocessor->params.max_chain_length);
    best_upper_cost = std::numeric_limits<double>::max();
    low_opt_trigger_margin = preprocessor->params.low_opt_trigger_margin;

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

    std::vector<std::vector<int>> routes = initializer->routes_constructor_with_split();
    current = new Individual(instance, preprocessor, routes, instance->compute_total_distance(routes),
        instance->compute_demand_sum_per_route(routes));
    routes.clear();
    routes.shrink_to_fit();

    leader->greedy_descent(current);
    follower->run(current);

    best_upper_cost = std::min(best_upper_cost, current->upper_cost);
    if (current->lower_cost < global_best->lower_cost) {
        *global_best = *current;
    }

    iter = 0L;
    idle_iter = 0L;
    reset_luby();
}

bool Shscs::run_chain_exploration() {
    const double incumbent_upper = current->upper_cost;

    const int chain_length = next_luby_length();

    leader->start_chain(current);
    for (int step = 0; step < chain_length; ++step) {
        const bool has_moved = leader->apply_random_operator_step();

        if (!has_moved) {
            continue; // failed operator also consumes one chain step
        }

        leader->export_working_individual(chain_candidate.get());
        best_upper_cost = std::min(best_upper_cost, chain_candidate->upper_cost);

        if (chain_candidate->upper_cost < best_upper_cost * low_opt_trigger_margin) {
            follower->run(chain_candidate.get());

            if (chain_candidate->lower_cost < global_best->lower_cost) {
                *global_best = *chain_candidate;
            }
        }

        if (chain_candidate->upper_cost < incumbent_upper - EPSILON) {
            *current = *chain_candidate;
            reset_luby();
            return true; // early break on first improving intermediate
        }
    }

    return false; // discard the chain
}

void Shscs::run_heuristic() {
    bool within_budget;
    const bool need_iteration_duration = (stop_criteria == 1) || enable_logging;

    do {
        const bool replaced = run_chain_exploration();

        if (replaced) {
            idle_iter = 0L;
        } else {
            ++idle_iter;
        }

        ++iter;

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
    log_evolution << "iters,global_best,current_upper,evals,time\n";
}

void Shscs::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.clear();
    log_evolution.close();
}

void Shscs::flush_row_into_evol_log() {
    oss_row_evol << iter << ",";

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

int Shscs::luby_value_u64(uint64_t i) noexcept {
    while (true) {
        uint64_t k = 1;
        while (((static_cast<uint64_t>(1) << k) - 1) < i) ++k;

        const uint64_t m = (static_cast<uint64_t>(1) << k) - 1;
        if (i == m) {
            return static_cast<int>(static_cast<uint64_t>(1) << (k - 1));
        }

        i = i - (static_cast<uint64_t>(1) << (k - 1)) + 1;
    }
}

int Shscs::next_luby_length() {
    const int v = luby_value_u64(luby_iter);
    ++luby_iter;
    return std::min(v, max_chain_length);
}

void Shscs::reset_luby() noexcept {
    luby_iter = 1U;
}
