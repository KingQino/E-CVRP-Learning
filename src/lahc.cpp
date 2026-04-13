//
// Created by Yinghao Qin on 09/06/2025.
//

#include "lahc.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kScoreW1 = 0.20;
constexpr double kScoreW2 = 0.30;
constexpr double kScoreW3 = 0.25;
constexpr double kScoreW4 = 0.25;
constexpr double kScoreIdleCap = 20.0;
constexpr double kScoreDriftCap = 0.01;
constexpr double kStrongRatioThreshold = 0.01;

struct RestartInsertionCandidate {
    int route_idx;
    int insert_pos;
    double delta;
    bool create_new_route;
};

int restart_remove_count(
    const int total_customers,
    const double restart_removal_fraction,
    const int restart_min_removed_customers
) {
    if (total_customers <= 1) return 0;

    const int fractional_remove = static_cast<int>(
        std::ceil(restart_removal_fraction * static_cast<double>(total_customers))
    );
    const int minimum_remove = std::min(restart_min_removed_customers, total_customers - 1);

    return std::clamp(std::max(1, std::max(fractional_remove, minimum_remove)), 1, total_customers - 1);
}

void clear_unused_routes(const Individual* ind) {
    for (int r = ind->num_routes; r < ind->route_cap; ++r) {
        std::fill_n(ind->routes[r], ind->node_cap, 0);
        ind->num_nodes_per_route[r] = 0;
        ind->demand_sum_per_route[r] = 0;
    }
}

void remove_customers_from_solution(Individual* ind, const Case* instance, const std::vector<int>& removed_customers) {
    std::vector<char> is_removed(static_cast<size_t>(instance->problem_size_), false);
    for (const int customer : removed_customers) {
        is_removed[static_cast<size_t>(customer)] = true;
    }

    const int depot = instance->depot_;
    int next_route = 0;

    for (int r = 0; r < ind->num_routes; ++r) {
        const int original_length = ind->num_nodes_per_route[r];
        int write_pos = 1;
        int route_load = 0;

        ind->routes[next_route][0] = depot;

        for (int j = 1; j < original_length - 1; ++j) {
            const int customer = ind->routes[r][j];
            if (is_removed[static_cast<size_t>(customer)]) continue;

            ind->routes[next_route][write_pos++] = customer;
            route_load += instance->get_customer_demand_(customer);
        }

        if (write_pos == 1) continue;

        ind->routes[next_route][write_pos++] = depot;
        ind->num_nodes_per_route[next_route] = write_pos;
        ind->demand_sum_per_route[next_route] = route_load;
        std::fill(ind->routes[next_route] + write_pos, ind->routes[next_route] + ind->node_cap, 0);
        ++next_route;
    }

    ind->num_routes = next_route;
    clear_unused_routes(ind);
}

bool randomized_cheapest_feasible_reinsert(
    Individual* ind,
    const Case* instance,
    std::mt19937& random_engine,
    const int customer,
    const int restart_rcl_size
) {
    const int demand = instance->get_customer_demand_(customer);
    const int max_capacity = instance->max_vehicle_capa_;
    const int depot = instance->depot_;

    std::vector<RestartInsertionCandidate> candidates;
    candidates.reserve(static_cast<size_t>(ind->num_routes) * 8U + 1U);

    for (int r = 0; r < ind->num_routes; ++r) {
        if (ind->demand_sum_per_route[r] + demand > max_capacity) continue;

        const int length = ind->num_nodes_per_route[r];
        for (int pos = 1; pos < length; ++pos) {
            const int prev = ind->routes[r][pos - 1];
            const int next = ind->routes[r][pos];
            const double delta =
                instance->distances_[prev][customer]
                + instance->distances_[customer][next]
                - instance->distances_[prev][next];

            candidates.push_back({r, pos, delta, false});
        }
    }

    if (ind->num_routes < ind->route_cap) {
        const double delta = 2.0 * instance->distances_[depot][customer];
        candidates.push_back({ind->num_routes, 1, delta, true});
    }

    if (candidates.empty()) return false;

    const int rcl_size = std::min(restart_rcl_size, static_cast<int>(candidates.size()));
    std::partial_sort(
        candidates.begin(),
        candidates.begin() + rcl_size,
        candidates.end(),
        [](const RestartInsertionCandidate& a, const RestartInsertionCandidate& b) {
            return a.delta < b.delta;
        }
    );

    std::uniform_int_distribution<int> pick_rcl(0, rcl_size - 1);
    const RestartInsertionCandidate& chosen = candidates[static_cast<size_t>(pick_rcl(random_engine))];

    if (chosen.create_new_route) {
        const int r = ind->num_routes;
        ind->routes[r][0] = depot;
        ind->routes[r][1] = customer;
        ind->routes[r][2] = depot;
        std::fill(ind->routes[r] + 3, ind->routes[r] + ind->node_cap, 0);
        ind->num_nodes_per_route[r] = 3;
        ind->demand_sum_per_route[r] = demand;
        ++ind->num_routes;
        return true;
    }

    int* route = ind->routes[chosen.route_idx];
    int& length = ind->num_nodes_per_route[chosen.route_idx];
    for (int idx = length; idx > chosen.insert_pos; --idx) {
        route[idx] = route[idx - 1];
    }
    route[chosen.insert_pos] = customer;
    ++length;
    ind->demand_sum_per_route[chosen.route_idx] += demand;
    return true;
}

int count_restart_relocatable_customers(const Individual* ind, const int source_route_limit) {
    int relocatable_customers = 0;
    for (int r = 0; r < source_route_limit; ++r) {
        relocatable_customers += std::max(0, ind->num_nodes_per_route[r] - 3);
    }
    return relocatable_customers;
}

bool relocate_customers_to_empty_routes(
    Individual* ind,
    const Case* instance,
    std::mt19937& random_engine
) {
    if (ind->num_routes >= ind->route_cap) return false;

    const int source_route_limit = ind->num_routes;
    int relocatable_customers = count_restart_relocatable_customers(ind, source_route_limit);
    if (relocatable_customers <= 0) return false;

    const int requested_empty_routes = static_cast<int>(std::ceil(0.10 * static_cast<double>(source_route_limit)));
    const int target_empty_routes = std::min(
        {requested_empty_routes, ind->route_cap - ind->num_routes, relocatable_customers}
    );
    if (target_empty_routes <= 0) return false;

    struct RestartRelocationCandidate {
        int route_idx;
        int pos;
        int customer;
        int demand;
    };

    const int depot = instance->depot_;
    const int max_capacity = instance->max_vehicle_capa_;
    bool moved_any = false;

    for (int opened = 0; opened < target_empty_routes; ++opened) {
        relocatable_customers = count_restart_relocatable_customers(ind, source_route_limit);
        const int remaining_empty_routes = target_empty_routes - opened - 1;
        const int max_move_count = std::min(3, relocatable_customers - remaining_empty_routes);
        if (max_move_count <= 0) break;

        std::uniform_int_distribution<int> pick_move_count(1, max_move_count);
        const int requested_move_count = pick_move_count(random_engine);

        const int new_route_idx = ind->num_routes;
        int* new_route = ind->routes[new_route_idx];
        new_route[0] = depot;
        new_route[1] = depot;
        std::fill(new_route + 2, new_route + ind->node_cap, 0);

        int new_length = 2;
        int new_load = 0;
        int moved_count = 0;

        while (moved_count < requested_move_count) {
            std::vector<RestartRelocationCandidate> candidates;
            candidates.reserve(static_cast<size_t>(source_route_limit) * 4U);

            for (int r = 0; r < source_route_limit; ++r) {
                const int length = ind->num_nodes_per_route[r];
                if (length <= 3) continue;

                int* route = ind->routes[r];
                for (int pos = 1; pos < length - 1; ++pos) {
                    const int customer = route[pos];
                    const int demand = instance->get_customer_demand_(customer);
                    if (new_load + demand > max_capacity) continue;
                    candidates.push_back({r, pos, customer, demand});
                }
            }

            if (candidates.empty()) break;

            std::uniform_int_distribution<int> pick_candidate(0, static_cast<int>(candidates.size()) - 1);
            const RestartRelocationCandidate& chosen = candidates[static_cast<size_t>(pick_candidate(random_engine))];

            int* source_route = ind->routes[chosen.route_idx];
            int& source_length = ind->num_nodes_per_route[chosen.route_idx];
            int& source_load = ind->demand_sum_per_route[chosen.route_idx];

            for (int pos = chosen.pos; pos < source_length - 1; ++pos) {
                source_route[pos] = source_route[pos + 1];
            }
            --source_length;
            std::fill(source_route + source_length, source_route + ind->node_cap, 0);
            source_load -= chosen.demand;

            new_route[new_length - 1] = chosen.customer;
            new_route[new_length] = depot;
            ++new_length;
            new_load += chosen.demand;
            ++moved_count;
        }

        if (moved_count == 0) {
            std::fill_n(new_route, ind->node_cap, 0);
            ind->num_nodes_per_route[new_route_idx] = 0;
            ind->demand_sum_per_route[new_route_idx] = 0;
            break;
        }

        std::fill(new_route + new_length, new_route + ind->node_cap, 0);
        ind->num_nodes_per_route[new_route_idx] = new_length;
        ind->demand_sum_per_route[new_route_idx] = new_load;
        ++ind->num_routes;
        moved_any = true;
    }

    return moved_any;
}

void perturb_restart_seed(
    Individual* ind,
    Case* instance,
    const Preprocessor* preprocessor,
    std::mt19937& random_engine
) {
    std::vector<int> customers = preprocessor->customer_ids_;
    const int num_to_remove = restart_remove_count(
        static_cast<int>(customers.size()),
        preprocessor->params.restart_removal_fraction,
        preprocessor->params.restart_min_removed_customers
    );

    if (num_to_remove == 0) {
        ind->lower_cost = std::numeric_limits<double>::max();
        return;
    }

    std::shuffle(customers.begin(), customers.end(), random_engine);
    customers.resize(static_cast<size_t>(num_to_remove));

    remove_customers_from_solution(ind, instance, customers);
    std::shuffle(customers.begin(), customers.end(), random_engine);

    for (const int customer : customers) {
        const bool inserted = randomized_cheapest_feasible_reinsert(
            ind,
            instance,
            random_engine,
            customer,
            preprocessor->params.restart_rcl_size
        );
        if (!inserted) continue;
    }

    // relocate_customers_to_empty_routes(ind, instance, random_engine);

    ind->upper_cost = instance->calculate_total_dist_follower(ind->routes, ind->num_routes, ind->num_nodes_per_route);
    ind->lower_cost = std::numeric_limits<double>::max();
    instance->evals_ += (instance->num_customer_ + ind->num_routes) / static_cast<double>(instance->problem_size_);
}
}

Lahc::Lahc(const int seed, Case* instance, Preprocessor* preprocessor)
: HeuristicInterface("LAHC", seed, instance, preprocessor) {
    enable_logging = preprocessor->params.enable_logging;
    stop_criteria = preprocessor->params.stop_criteria;

    iter = 0L;
    iter_global = 0L;
    idle_iter = 0L;
    no_full_impro_win_restart = 0L;
    no_upper_impro_win_restart = 0L;
    history_length = static_cast<long>(preprocessor->params.history_length);
    num_successful_moves_per_history = 0.;
    ratio_successful_moves = 1.0;
    cv = 0.0;
    drift = 0.0;
    score = 0.0;
    std_ratio = 1.0;
    low_opt_trigger_margin = preprocessor->params.low_opt_trigger_margin;
    history_list = vector<double>(history_length);
    current = nullptr;
    global_best_upper_cost = std::numeric_limits<double>::max();
    global_best = make_unique<Individual>(instance, preprocessor);
    history_std_baseline = 0.0;
    prev_history_mean = 0.0;
    prev_history_std = 0.0;
    history_noise = uniform_real_distribution(preprocessor->params.noise_lb, preprocessor->params.noise_ub); // Noise for history list
    restart_history_noise = uniform_real_distribution<>(1.0, preprocessor->params.noise_ub);
    restart_idx = 0;
    is_global_best_improved_from_last_cycle = false;
    is_upper_best_improved_from_last_cycle = false;
    restart_best_upper_cost = std::numeric_limits<double>::max();
    prof_leader_greedy_sec = 0.0;
    prof_leader_neigh_sec = 0.0;
    prof_follower_run_sec = 0.0;
    prof_follower_refine_sec = 0.0;
    prof_leader_neigh_calls = 0L;
    prof_follower_run_calls = 0L;

    initializer = new Initializer(random_engine, instance, preprocessor);
    leader = new LeaderMigrating(random_engine, instance, preprocessor);
    follower = new Follower(instance, preprocessor);
}

Lahc::~Lahc() {
    delete initializer;
    delete leader;
    delete follower;
    delete current;
}

void Lahc::restart_heuristic() {
    if (global_best->upper_cost >= std::numeric_limits<double>::max() / 2.0) {
        initialize_heuristic();
        return;
    }

    const double previous_restart_end_upper = restart_idx > 0
        ? restart_best_upper_cost
        : std::numeric_limits<double>::quiet_NaN();
    const double global_best_lower_before = global_best->lower_cost;
    const double global_best_upper_before = global_best_upper_cost;

    delete current;
    current = nullptr;
    ++restart_idx;
    no_full_impro_win_restart = 0L;
    no_upper_impro_win_restart = 0L;
    is_upper_best_improved_from_last_cycle = false;
    restart_best_upper_cost = std::numeric_limits<double>::max();

    const double base_upper_cost = global_best->upper_cost;
    const int restart_attempt_limit = std::max(1, preprocessor->params.restart_attempt_limit);
    bool accepted_restart = false;
    int attempts_used = 0;
    int accepted_attempt = -1;
    double sampled_best_upper = std::numeric_limits<double>::max();

    for (int attempt = 0; attempt < restart_attempt_limit; ++attempt) {
        Individual candidate(*global_best);
        candidate.lower_cost = std::numeric_limits<double>::max();

        perturb_restart_seed(&candidate, instance, preprocessor, random_engine);
        const double upper_after_perturb = candidate.upper_cost;
        const int routes_after_perturb = candidate.num_routes;

        leader->greedy_descent(&candidate);
        candidate.lower_cost = std::numeric_limits<double>::max();
        const double upper_after_greedy = candidate.upper_cost;
        const int routes_after_greedy = candidate.num_routes;
        sampled_best_upper = std::min(sampled_best_upper, candidate.upper_cost);
        attempts_used = attempt + 1;
        const bool accepted = candidate.upper_cost < base_upper_cost - EPSILON;

        if (enable_logging) {
            write_restart_attempt_log_row(
                attempt + 1,
                base_upper_cost,
                global_best_upper_before,
                upper_after_perturb,
                upper_after_greedy,
                upper_after_greedy - base_upper_cost,
                routes_after_perturb,
                routes_after_greedy,
                accepted
            );
        }

        if (accepted) {
            current = new Individual(candidate);
            accepted_restart = true;
            accepted_attempt = attempt + 1;
            break;
        }
    }

    const double sampled_best_delta_base = sampled_best_upper < std::numeric_limits<double>::max() / 2.0
        ? sampled_best_upper - base_upper_cost
        : std::numeric_limits<double>::quiet_NaN();

    const std::string restart_source = accepted_restart ? "elite_accept" : "fallback_random";

    if (!accepted_restart) {
        vector<vector<int>> routes = initializer->routes_constructor_with_split();
        current = new Individual(instance, preprocessor, routes, instance->compute_total_distance(routes),
            instance->compute_demand_sum_per_route(routes));
        routes.clear();
        routes.shrink_to_fit();
        leader->greedy_descent(current);
    }

    for (int i = 0; i < history_length; i++) {
        history_list[i] = current->upper_cost * restart_history_noise(random_engine);
    }

    follower->run(current);

    const bool lower_improved_on_entry = current->lower_cost < global_best_lower_before - EPSILON;
    const bool upper_improved_on_entry = current->upper_cost < global_best_upper_before - EPSILON;

    if (enable_logging) {
        write_restart_log_row(
            restart_source,
            base_upper_cost,
            global_best_upper_before,
            previous_restart_end_upper,
            restart_attempt_limit,
            attempts_used,
            accepted_attempt,
            sampled_best_upper,
            sampled_best_delta_base,
            current->upper_cost,
            current->lower_cost,
            current->num_routes,
            lower_improved_on_entry,
            upper_improved_on_entry
        );
    }

    if (current->lower_cost < global_best->lower_cost) {
        *global_best = *current;
        no_full_impro_win_restart = 0L;
        is_global_best_improved_from_last_cycle = true;
    }

    if (current->upper_cost < global_best_upper_cost) {
        global_best_upper_cost = current->upper_cost;
    }
    restart_best_upper_cost = current->upper_cost;
    is_upper_best_improved_from_last_cycle = true;

    iter = 0L;
    idle_iter = 0L;
    ratio_successful_moves = 1.0;
    cv = 0.0;
    drift = 0.0;
    score = 0.0;
    std_ratio = 1.0;
    history_std_baseline = 0.0;
    prev_history_mean = 0.0;
    prev_history_std = 0.0;
    num_successful_moves_per_history = static_cast<double>(history_length);
}

void Lahc::initialize_heuristic() {
    const double global_best_lower_before = global_best->lower_cost;
    const double global_best_upper_before = global_best_upper_cost;

    delete current;
    ++restart_idx;
    no_full_impro_win_restart = 0L;
    no_upper_impro_win_restart = 0L;
    is_upper_best_improved_from_last_cycle = false;
    restart_best_upper_cost = std::numeric_limits<double>::max();
    // vector<vector<int>> routes = initializer->routes_constructor_with_hien_method();
    vector<vector<int>> routes = initializer->routes_constructor_with_split();
    current = new Individual(instance, preprocessor, routes,instance->compute_total_distance(routes),
        instance->compute_demand_sum_per_route(routes));
    routes.clear();
    routes.shrink_to_fit();

    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        leader->greedy_descent(current);
        prof_leader_greedy_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    } else {
        leader->greedy_descent(current);
    }

    for (int i =0; i < history_length; i++) {
        history_list[i] = current->upper_cost * history_noise(random_engine);
    }

    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        follower->run(current);
        prof_follower_run_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        ++prof_follower_run_calls;
    } else {
        follower->run(current);
    }

    const bool lower_improved_on_entry = current->lower_cost < global_best_lower_before - EPSILON;
    const bool upper_improved_on_entry = current->upper_cost < global_best_upper_before - EPSILON;

    if (enable_logging) {
        write_restart_log_row(
            "init",
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN(),
            0,
            0,
            -1,
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN(),
            current->upper_cost,
            current->lower_cost,
            current->num_routes,
            lower_improved_on_entry,
            upper_improved_on_entry
        );
    }

    if (current->lower_cost < global_best->lower_cost) {
        *global_best = *current;
        no_full_impro_win_restart = 0L;
        is_global_best_improved_from_last_cycle = true;
    }

    this->global_best_upper_cost = std::min(global_best_upper_cost,current->upper_cost);
    this->restart_best_upper_cost = current->upper_cost;
    this->is_upper_best_improved_from_last_cycle = true;

    this->iter = 0L;
    this->idle_iter = 0L;
    this->ratio_successful_moves = 1.0; // the largest decimal value
    this->cv = 0.0;
    this->drift = 0.0;
    this->score = 0.0;
    this->std_ratio = 1.0;
    this->history_std_baseline = 0.0;
    this->prev_history_mean = 0.0;
    this->prev_history_std = 0.0;
    this->num_successful_moves_per_history = static_cast<double>(history_length);
}

void Lahc::run_heuristic() {
    bool within_budget;
    const bool need_iteration_duration = (stop_criteria == 1) || enable_logging;

    do {

        const double current_cost = current->upper_cost;

        const auto v = iter % history_length;
        double history_cost = history_list[v];

        // When v == 0, it means we have completed a full cycle of history length iterations,
        // and it's time to evaluate the monitoring indicators and consider potential perturbations or restarts
        // based on the observed search behaviour.
        if (v == 0L) {
            if (iter > 0L && !is_global_best_improved_from_last_cycle) {
                ++no_full_impro_win_restart;
            }
            if (iter > 0L && !is_upper_best_improved_from_last_cycle) {
                ++no_upper_impro_win_restart;
            }

            history_list_metrics = calculate_statistical_indicators(history_list);

            if (iter == 0L) {
                history_std_baseline = history_list_metrics.std;
                drift = 0.0;
            } else {
                const double mean_drift = std::abs(prev_history_mean) > EPSILON
                    ? std::abs(history_list_metrics.avg - prev_history_mean) / std::abs(prev_history_mean)
                    : 0.0;
                const double std_drift = history_std_baseline > EPSILON
                    ? std::abs(history_list_metrics.std - prev_history_std) / history_std_baseline
                    : 0.0;
                drift = mean_drift + std_drift;
            }
            cv = std::abs(history_list_metrics.avg) > EPSILON
                ? history_list_metrics.std / history_list_metrics.avg
                : 0.0;
            std_ratio = history_std_baseline > EPSILON
                ? history_list_metrics.std / history_std_baseline
                : 1.0;
            prev_history_mean = history_list_metrics.avg;
            prev_history_std = history_list_metrics.std;

            ratio_successful_moves = num_successful_moves_per_history / static_cast<double>(history_length);
            if (enable_logging && iter > 0L) {
                const double idle_component = std::min(static_cast<double>(no_full_impro_win_restart) / kScoreIdleCap, 1.0);
                const double drift_component = std::min(drift / kScoreDriftCap, 1.0);
                score = kScoreW1 * idle_component
                      + kScoreW2 * (1.0 - std::sqrt(ratio_successful_moves))
                      + kScoreW3 * (1.0 - std_ratio)
                      + kScoreW4 * (1.0 - drift_component);
            }

            if (ratio_successful_moves <= kStrongRatioThreshold) {
                break;
            }

            if (enable_logging) {
                flush_row_into_evol_log();
            }
            num_successful_moves_per_history = 0.;
            is_global_best_improved_from_last_cycle = false;
            is_upper_best_improved_from_last_cycle = false;
        }

        bool has_moved;
        if (enable_logging) {
            const auto t0 = std::chrono::high_resolution_clock::now();
            has_moved = leader->neighbourhood_explore(current, history_cost);
            prof_leader_neigh_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            ++prof_leader_neigh_calls;
        } else {
            has_moved = leader->neighbourhood_explore(current, history_cost);
        }
        if (has_moved) num_successful_moves_per_history++;
        double candidate_cost = current->upper_cost;
        if (candidate_cost < restart_best_upper_cost - EPSILON) {
            restart_best_upper_cost = candidate_cost;
            no_upper_impro_win_restart = 0L;
            is_upper_best_improved_from_last_cycle = true;
        }
        if (candidate_cost < global_best_upper_cost - EPSILON) {
            global_best_upper_cost = candidate_cost;
        }

        // idle judgement and counting
        idle_iter = candidate_cost >= current_cost ? idle_iter + 1 : 0;
        // update the history list
        history_list[v] = std::min(candidate_cost, history_cost);

        iter++;
        iter_global++;
        if (need_iteration_duration) {
            duration = std::chrono::high_resolution_clock::now() - start;
        }

        if (has_moved && candidate_cost < global_best_upper_cost * low_opt_trigger_margin) {
            if (enable_logging) {
                const auto t0 = std::chrono::high_resolution_clock::now();
                follower->run(current);
                prof_follower_run_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
                ++prof_follower_run_calls;
            } else {
                follower->run(current);
            }
            if (current->lower_cost < global_best->lower_cost) {
                *global_best = *current;
                no_full_impro_win_restart = 0L;
                is_global_best_improved_from_last_cycle = true;
            }
        }

        within_budget = stop_criteria == 0 ? !stop_criteria_max_evals() : !stop_criteria_max_exec_time(duration);
    } while ((iter < 100'000L || idle_iter < iter / 50) && within_budget);

}

double Lahc::run() {
    // Initialize time variables
    start = std::chrono::high_resolution_clock::now();
    duration = std::chrono::duration<double>::zero();
    iter_global = 0L;
    restart_idx = 0;
    no_full_impro_win_restart = 0L;
    no_upper_impro_win_restart = 0L;
    is_global_best_improved_from_last_cycle = false;
    is_upper_best_improved_from_last_cycle = false;
    cv = 0.0;
    drift = 0.0;
    score = 0.0;
    std_ratio = 1.0;
    history_std_baseline = 0.0;
    prev_history_mean = 0.0;
    prev_history_std = 0.0;
    restart_best_upper_cost = std::numeric_limits<double>::max();
    global_best_upper_cost = std::numeric_limits<double>::max();
    global_best->lower_cost = std::numeric_limits<double>::max();
    global_best->upper_cost = std::numeric_limits<double>::max();
    prof_leader_greedy_sec = 0.0;
    prof_leader_neigh_sec = 0.0;
    prof_follower_run_sec = 0.0;
    prof_follower_refine_sec = 0.0;
    prof_leader_neigh_calls = 0L;
    prof_follower_run_calls = 0L;

    if (enable_logging) {
        open_log_for_evolution();  // Open log if logging is enabled
    }


    switch (stop_criteria) {
        case 0:
            while (!stop_criteria_max_evals()) {
                if (restart_idx == 0) {
                    initialize_heuristic();
                } else {
                    restart_heuristic();
                }
                run_heuristic();
            }
            break;
        case 1:
            while (!stop_criteria_max_exec_time(duration)) {
                if (restart_idx == 0) {
                    initialize_heuristic();
                } else {
                    restart_heuristic();
                }
                run_heuristic();
                duration = std::chrono::high_resolution_clock::now() - start;
            }
            break;

        default:
            std::cerr << "Invalid stop criteria option!" << std::endl;
            break;
    }

    // Optional final exact refinement for the best upper-level solution
    if (preprocessor->params.enable_final_refinement) {
        if (enable_logging) {
            const auto t0 = std::chrono::high_resolution_clock::now();
            const double prev_best_lower = global_best->lower_cost;
            follower->refine(global_best.get());
            if (global_best->lower_cost < prev_best_lower) {
                no_full_impro_win_restart = 0L;
            }
            prof_follower_refine_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        } else {
            const double prev_best_lower = global_best->lower_cost;
            follower->refine(global_best.get());
            if (global_best->lower_cost < prev_best_lower) {
                no_full_impro_win_restart = 0L;
            }
        }
    } else {
            follower->run_with_variables(global_best.get());
    }

    if (enable_logging) {
        flush_row_into_evol_log();
        close_log_for_evolution();  // Close log if logging is enabled
        save_log_for_solution();    // Save the log if logging is enabled
        save_log_for_profile();     // Save lightweight timing profile
    }

    return global_best->lower_cost;
}

void Lahc::open_log_for_evolution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
    / this->name
    / instance->instance_name_
    / to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "evols." + instance->instance_name_ + ".csv";
    log_evolution.open(directory / file_name);
    log_evolution << "restart,iter_global,global_best,min,max,mean,std,ratio_moves,no_full_impro_win_restart,no_upper_impro_win_restart,restart_best_upper_cost,std_ratio,cv,drift,score,evals,time\n";

    const string restart_file_name = "restarts." + instance->instance_name_ + ".csv";
    log_restart.open(directory / restart_file_name);
    log_restart << "restart,restart_source,base_upper_accept,global_best_upper_so_far,prev_restart_end_upper,attempt_limit,attempts_used,accepted_attempt,sampled_best_upper,sampled_best_delta_base,restart_entry_upper,restart_entry_lower,restart_entry_routes,lower_improved_on_entry,upper_improved_on_entry,evals,time\n";

    const string restart_attempt_file_name = "restart_attempts." + instance->instance_name_ + ".csv";
    log_restart_attempt.open(directory / restart_attempt_file_name);
    log_restart_attempt << "restart,attempt,base_upper_accept,global_best_upper_so_far,upper_after_perturb,upper_after_greedy,delta_vs_base_upper,routes_after_perturb,routes_after_greedy,accepted,evals,time\n";
}

void Lahc::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.clear();
    log_evolution.close();
    if (log_restart.is_open()) {
        log_restart.close();
    }
    if (log_restart_attempt.is_open()) {
        log_restart_attempt.close();
    }
}

void Lahc::flush_row_into_evol_log() {
    oss_row_evol << restart_idx << "," << iter_global << ",";

    if (global_best->lower_cost > 1e6) {
        oss_row_evol << std::scientific << std::setprecision(3) << global_best->lower_cost;
    } else {
        oss_row_evol << std::fixed << std::setprecision(3) << global_best->lower_cost;
    }

    // Reset to default float formatting
    oss_row_evol << std::defaultfloat << ",";

    // Ensure fixed precision for history metrics
    oss_row_evol << std::fixed << std::setprecision(3)
                 << history_list_metrics.min << ","
                 << history_list_metrics.max << ","
                 << history_list_metrics.avg << ","
                 << history_list_metrics.std << ","
                 << ratio_successful_moves << ","
                 << no_full_impro_win_restart << ","
                 << no_upper_impro_win_restart << ","
                 << restart_best_upper_cost << ","
                 << std_ratio << ","
                 << cv << ","
                 << drift << ","
                 << score << ","
                 << std::fixed << std::setprecision(2)
                 << instance->get_evals() << ","
                 << duration.count()
                 << "\n";
}

void Lahc::save_log_for_solution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
    / this->name
    / instance->instance_name_
    / to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "solution." + instance->instance_name_ + ".txt";

    log_solution.open(directory / file_name);
    log_solution << fixed << setprecision(5) << global_best->lower_cost << endl;
    for (int i = 0; i < follower->num_routes; ++i) {
        for (int j = 0; j < follower->lower_num_nodes_per_route[i]; ++j) {
            log_solution << follower->lower_routes[i][j] << ",";
        }
        log_solution << endl;
    }
    log_solution.close();
}

void Lahc::save_log_for_profile() const {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
    / this->name
    / instance->instance_name_
    / to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "profile." + instance->instance_name_ + ".txt";
    std::ofstream log_profile(directory / file_name);

    const double leader_total = prof_leader_greedy_sec + prof_leader_neigh_sec;
    const double follower_total = prof_follower_run_sec + prof_follower_refine_sec;
    const double measured_total = leader_total + follower_total;
    const double leader_share = measured_total > 0.0 ? (100.0 * leader_total / measured_total) : 0.0;
    const double follower_share = measured_total > 0.0 ? (100.0 * follower_total / measured_total) : 0.0;

    auto write_profile_row = [&](const char* label, const double time_sec, const long calls, const double share_pct) {
        const double avg_ms_per_call = calls > 0 ? (1e3 * time_sec / static_cast<double>(calls)) : 0.0;
        log_profile << std::left << std::setw(20) << label
                    << std::right
                    << std::setw(14) << std::fixed << std::setprecision(6) << time_sec
                    << std::setw(12) << calls
                    << std::setw(16) << std::fixed << std::setprecision(3) << avg_ms_per_call
                    << std::setw(14) << std::fixed << std::setprecision(3) << share_pct
                    << "\n";
    };

    log_profile << "lahc_component_profile\n";
    log_profile << std::left
                << std::setw(20) << "component"
                << std::right
                << std::setw(14) << "time_sec"
                << std::setw(12) << "calls"
                << std::setw(16) << "avg_ms/call"
                << std::setw(14) << "share(%)"
                << "\n";
    log_profile << std::string(76, '-') << "\n";
    write_profile_row("leader_greedy", prof_leader_greedy_sec, std::max(1, restart_idx), measured_total > 0.0 ? (100.0 * prof_leader_greedy_sec / measured_total) : 0.0);
    write_profile_row("leader_neigh", prof_leader_neigh_sec, prof_leader_neigh_calls, measured_total > 0.0 ? (100.0 * prof_leader_neigh_sec / measured_total) : 0.0);
    write_profile_row("leader_total", leader_total, prof_leader_neigh_calls, leader_share);
    write_profile_row("follower_run", prof_follower_run_sec, prof_follower_run_calls, measured_total > 0.0 ? (100.0 * prof_follower_run_sec / measured_total) : 0.0);
    write_profile_row("follower_final", prof_follower_refine_sec, 1L, measured_total > 0.0 ? (100.0 * prof_follower_refine_sec / measured_total) : 0.0);
    write_profile_row("follower_total", follower_total, prof_follower_run_calls, follower_share);
    log_profile << "\n";

    leader->write_operator_profile(log_profile);

    log_profile.close();
}

void Lahc::write_restart_log_row(
    const std::string& restart_source,
    const double base_upper_accept,
    const double global_best_upper_so_far,
    const double prev_restart_end_upper,
    const int attempt_limit,
    const int attempts_used,
    const int accepted_attempt,
    const double sampled_best_upper,
    const double sampled_best_delta_base,
    const double restart_entry_upper,
    const double restart_entry_lower,
    const int restart_entry_routes,
    const bool lower_improved_on_entry,
    const bool upper_improved_on_entry
) {
    if (!log_restart.is_open()) return;
    const double elapsed_sec = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - start).count();

    auto write_value = [&](const double value) {
        if (std::isnan(value)) {
            log_restart << "nan";
            return;
        }

        if (std::isinf(value)) {
            log_restart << (value > 0.0 ? "inf" : "-inf");
            return;
        }

        if (std::abs(value) > 1e6) {
            log_restart << std::scientific << std::setprecision(3) << value;
        } else {
            log_restart << std::fixed << std::setprecision(3) << value;
        }
        log_restart << std::defaultfloat;
    };

    log_restart << restart_idx << ","
                << restart_source << ",";
    write_value(base_upper_accept);
    log_restart << ",";
    write_value(global_best_upper_so_far);
    log_restart << ",";
    write_value(prev_restart_end_upper);
    log_restart << ","
                << attempt_limit << ","
                << attempts_used << ","
                << accepted_attempt << ",";
    write_value(sampled_best_upper);
    log_restart << ",";
    write_value(sampled_best_delta_base);
    log_restart << ",";
    write_value(restart_entry_upper);
    log_restart << ",";
    write_value(restart_entry_lower);
    log_restart << ","
                << restart_entry_routes << ","
                << (lower_improved_on_entry ? 1 : 0) << ","
                << (upper_improved_on_entry ? 1 : 0) << ","
                << std::fixed << std::setprecision(2) << instance->get_evals() << ","
                << elapsed_sec
                << "\n";
    log_restart << std::defaultfloat;
}

void Lahc::write_restart_attempt_log_row(
    const int attempt,
    const double base_upper_accept,
    const double global_best_upper_so_far,
    const double upper_after_perturb,
    const double upper_after_greedy,
    const double delta_vs_base_upper,
    const int routes_after_perturb,
    const int routes_after_greedy,
    const bool accepted
) {
    if (!log_restart_attempt.is_open()) return;
    const double elapsed_sec = std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - start).count();

    auto write_value = [&](const double value) {
        if (std::isnan(value)) {
            log_restart_attempt << "nan";
            return;
        }

        if (std::isinf(value)) {
            log_restart_attempt << (value > 0.0 ? "inf" : "-inf");
            return;
        }

        if (std::abs(value) > 1e6) {
            log_restart_attempt << std::scientific << std::setprecision(3) << value;
        } else {
            log_restart_attempt << std::fixed << std::setprecision(3) << value;
        }
        log_restart_attempt << std::defaultfloat;
    };

    log_restart_attempt << restart_idx << ","
                        << attempt << ",";
    write_value(base_upper_accept);
    log_restart_attempt << ",";
    write_value(global_best_upper_so_far);
    log_restart_attempt << ",";
    write_value(upper_after_perturb);
    log_restart_attempt << ",";
    write_value(upper_after_greedy);
    log_restart_attempt << ",";
    write_value(delta_vs_base_upper);
    log_restart_attempt << ","
                        << routes_after_perturb << ","
                        << routes_after_greedy << ","
                        << (accepted ? 1 : 0) << ","
                        << std::fixed << std::setprecision(2) << instance->get_evals() << ","
                        << elapsed_sec
                        << "\n";
    log_restart_attempt << std::defaultfloat;
}
