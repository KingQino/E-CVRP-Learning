//
// Created by Codex on 15/04/2026.
//

#include "basin_search.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numeric>

namespace fs = std::filesystem;

namespace {
constexpr double kBootstrapQualityWeight = 0.65;
constexpr double kBootstrapDiversityWeight = 0.35;
constexpr double kBootstrapSimilarityPenaltyWeight = 0.50;

int calc_adaptive_bootstrap_screen_pool_size(const Case& instance) {
    return std::clamp(12 + instance.num_customer_ / 20, 14, 48);
}

int calc_adaptive_bootstrap_keep_count(const int screen_pool_size) {
    return std::clamp(2 + screen_pool_size / 4, 4, 12);
}

double calc_adaptive_bootstrap_diversity_threshold(const Case& instance) {
    const double size_ratio = std::clamp(static_cast<double>(instance.num_customer_) / 1000.0, 0.0, 1.0);
    return 0.78 + 0.06 * size_ratio;
}

int calc_bootstrap_elite_keep_count(const int shortlist_size) {
    if (shortlist_size >= 10) return 3;
    if (shortlist_size >= 6) return 2;
    return 1;
}
} // namespace

BasinSearch::BasinCandidate::BasinCandidate(Case* instance, Preprocessor* preprocessor)
    : solution(std::make_unique<Individual>(instance, preprocessor)),
      signature(),
      follower_checked(false),
      discovery_iter(0L),
      max_similarity_to_archive(0.0) {
}

BasinSearch::ExploredBasinRep::ExploredBasinRep(Case* instance, Preprocessor* preprocessor)
    : solution(std::make_unique<Individual>(instance, preprocessor)),
      signature(),
      follower_checked(false),
      completion_cycle(0L) {
}

BasinSearch::BasinSearch(const int seed, Case* instance, Preprocessor* preprocessor)
    : HeuristicInterface("BASINSEARCH", seed, instance, preprocessor) {
    enable_logging = preprocessor->params.enable_logging;
    stop_criteria = preprocessor->params.stop_criteria;

    iter_global = 0L;
    cycle_idx = 0L;
    guided_restart_count = 0L;
    random_restart_count = 0L;

    explore_iter = 0L;
    explore_idle_iter = 0L;
    lahc_iter = 0L;
    lahc_idle_iter = 0L;
    explore_total_iters = 0L;
    lahc_total_iters = 0L;

    history_length = static_cast<long>(preprocessor->params.history_length);
    num_successful_moves_per_history = 0.0;
    ratio_successful_moves = 1.0;
    low_opt_trigger_margin = preprocessor->params.low_opt_trigger_margin;
    history_list = vector<double>(history_length);

    current = std::make_unique<Individual>(instance, preprocessor);
    candidate = std::make_unique<Individual>(instance, preprocessor);
    global_best_upper = std::make_unique<Individual>(instance, preprocessor);
    global_best_lower = std::make_unique<Individual>(instance, preprocessor);
    global_best_upper->upper_cost = std::numeric_limits<double>::max();
    global_best_lower->upper_cost = std::numeric_limits<double>::max();

    initializer = new Initializer(random_engine, instance, preprocessor);
    leader = new LeaderSingle(random_engine, instance, preprocessor);
    follower = new Follower(instance, preprocessor);

    start_deviation = preprocessor->params.basin_start_deviation;
    adaptive_decay = preprocessor->params.basin_decay;
    adaptive_score_accepted = preprocessor->params.basin_score_accepted;
    adaptive_score_improved = preprocessor->params.basin_score_improved;
    adaptive_score_global_best = preprocessor->params.basin_score_global_best;
    min_destroy_ratio = preprocessor->params.basin_min_destroy_ratio;
    max_destroy_ratio = preprocessor->params.basin_max_destroy_ratio;
    min_destroy_abs = preprocessor->params.basin_min_destroy_abs;
    max_destroy_abs = preprocessor->params.basin_max_destroy_abs;
    geo_destroy_rand_factor = preprocessor->params.basin_geo_destroy_rand_factor;
    history_destroy_rand_factor = preprocessor->params.basin_history_destroy_rand_factor;
    repair_rand_factor = preprocessor->params.basin_repair_rand_factor;

    explore_idle_limit = preprocessor->params.basin_idle_limit;
    promising_candidate_count = preprocessor->params.basin_num_candidates;
    guided_restart_probability = preprocessor->params.basin_guided_restart_probability;
    diversity_similarity_threshold = preprocessor->params.basin_diversity_threshold;

    const int adaptive_bootstrap_pool_size = calc_adaptive_bootstrap_screen_pool_size(*instance);
    bootstrap_screen_pool_size = preprocessor->params.basin_bootstrap_pool_overridden
        ? std::max(1, preprocessor->params.basin_bootstrap_screen_pool_size)
        : adaptive_bootstrap_pool_size;

    const int adaptive_bootstrap_keep_count = calc_adaptive_bootstrap_keep_count(bootstrap_screen_pool_size);
    bootstrap_keep_count = preprocessor->params.basin_bootstrap_keep_overridden
        ? std::clamp(preprocessor->params.basin_bootstrap_keep_count, 1, bootstrap_screen_pool_size)
        : std::clamp(adaptive_bootstrap_keep_count, 1, bootstrap_screen_pool_size);

    const double adaptive_bootstrap_diversity_threshold = calc_adaptive_bootstrap_diversity_threshold(*instance);
    bootstrap_diversity_threshold = preprocessor->params.basin_bootstrap_diversity_overridden
        ? std::clamp(preprocessor->params.basin_bootstrap_diversity_threshold, 0.0, 1.0)
        : adaptive_bootstrap_diversity_threshold;

    history_noise = std::uniform_real_distribution(preprocessor->params.noise_lb, preprocessor->params.noise_ub);

    best_arc_cost = std::vector<std::vector<double>>(instance->problem_size_,
        std::vector<double>(instance->problem_size_, std::numeric_limits<double>::max() / 1024.0));

    stage_best_upper_cost = std::numeric_limits<double>::max();
    last_destroy_idx = -1;
    last_repair_idx = -1;

    last_candidate_selection_mode.clear();
    last_candidate_count = 0;
    last_selected_upper_cost = std::numeric_limits<double>::quiet_NaN();
    last_selected_lower_cost = std::numeric_limits<double>::quiet_NaN();
    last_basin_upper_cost = std::numeric_limits<double>::quiet_NaN();
    last_basin_lower_cost = std::numeric_limits<double>::quiet_NaN();
    last_archive_similarity = std::numeric_limits<double>::quiet_NaN();

    prof_seed_sec = 0.0;
    prof_leader_greedy_sec = 0.0;
    prof_lahc_neigh_sec = 0.0;
    prof_follower_run_sec = 0.0;
    prof_follower_refine_sec = 0.0;
    prof_lahc_neigh_calls = 0L;
    prof_follower_run_calls = 0L;

    reset_adaptive_state();
}

BasinSearch::~BasinSearch() {
    delete initializer;
    delete leader;
    delete follower;
}

void BasinSearch::reset_adaptive_state() {
    destroy_weights.fill(1.0);
    repair_weights.fill(1.0);
    destroy_calls.fill(0L);
    repair_calls.fill(0L);
    destroy_successes.fill(0L);
    repair_successes.fill(0L);
    destroy_time_sec.fill(0.0);
    repair_time_sec.fill(0.0);

    for (auto& row : best_arc_cost) {
        std::fill(row.begin(), row.end(), std::numeric_limits<double>::max() / 1024.0);
    }

    promising_candidates.clear();
    stage_best_upper_cost = std::numeric_limits<double>::max();
    last_destroy_idx = -1;
    last_repair_idx = -1;
}

void BasinSearch::refresh_duration() {
    duration = std::chrono::high_resolution_clock::now() - start;
}

bool BasinSearch::within_global_budget() {
    if (stop_criteria == 1 || enable_logging) {
        refresh_duration();
    }
    return stop_criteria == 0 ? !stop_criteria_max_evals() : !stop_criteria_max_exec_time(duration);
}

void BasinSearch::run_recorded_sweep_descent(Individual* ind) {
    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        leader->sweep_descent(ind);
        prof_leader_greedy_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    } else {
        leader->sweep_descent(ind);
    }
}

void BasinSearch::run_recorded_greedy_descent(Individual* ind) {
    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        leader->greedy_descent(ind);
        prof_leader_greedy_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    } else {
        leader->greedy_descent(ind);
    }
}

void BasinSearch::update_global_bests(const Individual& ind, const bool follower_checked) {
    if (ind.upper_cost < global_best_upper->upper_cost - EPSILON) {
        *global_best_upper = ind;
    }

    if (follower_checked && ind.lower_cost < global_best_lower->lower_cost - EPSILON) {
        *global_best_lower = ind;
    }
}

void BasinSearch::run_follower_and_update(Individual* ind) {
    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        follower->run(ind);
        prof_follower_run_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        ++prof_follower_run_calls;
    } else {
        follower->run(ind);
    }
    update_global_bests(*ind, true);
}

void BasinSearch::construct_random_seed(Individual* seed_solution) const {
    const vector<vector<int>> routes = initializer->routes_constructor_with_split();
    seed_solution->load_routes(routes,
                               instance->compute_total_distance(routes),
                               instance->compute_demand_sum_per_route(routes));
}

void BasinSearch::prepare_random_seed(Individual* seed_solution) const {
    construct_random_seed(seed_solution);
    leader->sweep_descent(seed_solution);
}

void BasinSearch::prepare_guided_seed(Individual* seed_solution) const {
    *seed_solution = *global_best_lower;
}

void BasinSearch::initialize_heuristic() {
    ++cycle_idx;

    if (cycle_idx == 1L) {
        last_seed_label = "bootstrap";
        ++random_restart_count;
        construct_random_seed(current.get());
        if (enable_logging) {
            log_event("init", 0L, "restart_seeded",
                      current->upper_cost,
                      current->lower_cost,
                      static_cast<double>(cycle_idx),
                      0.0,
                      last_seed_label);
        }
        return;
    }

    const bool use_guided_restart = global_best_lower->lower_cost < std::numeric_limits<double>::max() / 4.0 &&
        uniform_real_dist(random_engine) < guided_restart_probability;

    if (use_guided_restart) {
        last_seed_label = "guided";
        ++guided_restart_count;
        prepare_guided_seed(current.get());
        update_global_bests(*current, true);
    } else {
        last_seed_label = "random";
        ++random_restart_count;
        prepare_random_seed(current.get());
        update_global_bests(*current, false);
    }

    if (enable_logging) {
        log_event("init", 0L, "restart_seeded",
                  current->upper_cost,
                  current->lower_cost,
                  static_cast<double>(cycle_idx),
                  use_guided_restart ? 1.0 : 0.0,
                  last_seed_label);
    }
}

void BasinSearch::export_working_solution(const Individual* ind, WorkingSolution& work) const {
    work.routes.clear();
    work.route_demands.clear();
    work.removed_customers.clear();

    work.routes.reserve(ind->num_routes);
    work.route_demands.reserve(ind->num_routes);

    for (int i = 0; i < ind->num_routes; ++i) {
        work.routes.emplace_back(ind->routes[i], ind->routes[i] + ind->num_nodes_per_route[i]);
        work.route_demands.push_back(ind->demand_sum_per_route[i]);
    }
}

void BasinSearch::load_working_solution(Individual* ind, const WorkingSolution& work) const {
    ind->clean();
    ind->load_routes(work.routes,
                     instance->compute_total_distance(work.routes),
                     work.route_demands);
}

int BasinSearch::calc_destroy_count() {
    int min_remove = std::max(min_destroy_abs,
        static_cast<int>(min_destroy_ratio * static_cast<double>(instance->num_customer_)));
    int max_remove = std::min(max_destroy_abs,
        static_cast<int>(max_destroy_ratio * static_cast<double>(instance->num_customer_)));

    min_remove = std::min(min_remove, instance->num_customer_);
    max_remove = std::min(max_remove, instance->num_customer_);
    if (min_remove > max_remove) min_remove = max_remove;
    if (max_remove <= 0) return 0;

    std::uniform_int_distribution<int> destroy_dist(min_remove, max_remove);
    return destroy_dist(random_engine);
}

void BasinSearch::remove_customers_from_routes(WorkingSolution& work, const vector<int>& selected_customers) const {
    if (selected_customers.empty()) return;

    std::vector<bool> is_removed(instance->problem_size_, false);
    work.removed_customers.clear();
    work.removed_customers.reserve(selected_customers.size());
    for (const int customer : selected_customers) {
        if (!is_removed[customer]) {
            is_removed[customer] = true;
            work.removed_customers.push_back(customer);
        }
    }

    vector<vector<int>> new_routes;
    vector<int> new_demands;
    new_routes.reserve(work.routes.size());
    new_demands.reserve(work.route_demands.size());

    for (const auto& route : work.routes) {
        vector<int> new_route;
        new_route.reserve(route.size());
        new_route.push_back(instance->depot_);

        int demand_sum = 0;
        for (int pos = 1; pos < static_cast<int>(route.size()) - 1; ++pos) {
            const int node = route[pos];
            if (is_removed[node]) continue;
            new_route.push_back(node);
            demand_sum += instance->get_customer_demand_(node);
        }

        new_route.push_back(instance->depot_);
        if (new_route.size() > 2) {
            new_routes.push_back(std::move(new_route));
            new_demands.push_back(demand_sum);
        }
    }

    work.routes = std::move(new_routes);
    work.route_demands = std::move(new_demands);
}

void BasinSearch::destroy_random(WorkingSolution& work) {
    vector<int> assigned_customers;
    assigned_customers.reserve(instance->num_customer_);
    for (const auto& route : work.routes) {
        for (int pos = 1; pos < static_cast<int>(route.size()) - 1; ++pos) {
            assigned_customers.push_back(route[pos]);
        }
    }

    const int n_remove = std::min(calc_destroy_count(), static_cast<int>(assigned_customers.size()));
    vector<int> selected;
    selected.reserve(n_remove);

    for (int removed = 0; removed < n_remove && !assigned_customers.empty(); ++removed) {
        std::uniform_int_distribution<int> dist(0, static_cast<int>(assigned_customers.size()) - 1);
        const int idx = dist(random_engine);
        selected.push_back(assigned_customers[idx]);
        assigned_customers[idx] = assigned_customers.back();
        assigned_customers.pop_back();
    }

    remove_customers_from_routes(work, selected);
}

void BasinSearch::destroy_geo(WorkingSolution& work) {
    vector<int> remaining_customers;
    remaining_customers.reserve(instance->num_customer_);
    for (const auto& route : work.routes) {
        for (int pos = 1; pos < static_cast<int>(route.size()) - 1; ++pos) {
            remaining_customers.push_back(route[pos]);
        }
    }

    const int n_remove = std::min(calc_destroy_count(), static_cast<int>(remaining_customers.size()));
    if (n_remove <= 0) {
        work.removed_customers.clear();
        return;
    }

    vector<int> selected;
    selected.reserve(n_remove);

    {
        std::uniform_int_distribution<int> dist(0, static_cast<int>(remaining_customers.size()) - 1);
        const int idx = dist(random_engine);
        selected.push_back(remaining_customers[idx]);
        remaining_customers[idx] = remaining_customers.back();
        remaining_customers.pop_back();
    }

    while (static_cast<int>(selected.size()) < n_remove && !remaining_customers.empty()) {
        std::uniform_int_distribution<int> removed_dist(0, static_cast<int>(selected.size()) - 1);
        const int anchor = selected[removed_dist(random_engine)];

        vector<pair<double, int>> dist_to_anchor;
        dist_to_anchor.reserve(remaining_customers.size());
        for (int idx = 0; idx < static_cast<int>(remaining_customers.size()); ++idx) {
            dist_to_anchor.emplace_back(instance->get_distance(anchor, remaining_customers[idx]), idx);
        }

        std::sort(dist_to_anchor.begin(), dist_to_anchor.end(),
            [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

        const int offset = static_cast<int>(pow(uniform_real_dist(random_engine), geo_destroy_rand_factor) *
            static_cast<double>(dist_to_anchor.size() - 1));
        const int chosen_idx = dist_to_anchor[offset].second;
        selected.push_back(remaining_customers[chosen_idx]);
        remaining_customers[chosen_idx] = remaining_customers.back();
        remaining_customers.pop_back();
    }

    remove_customers_from_routes(work, selected);
}

void BasinSearch::destroy_history(WorkingSolution& work) {
    struct HistoryCandidate {
        int customer;
        double score;
    };

    vector<HistoryCandidate> candidates;
    candidates.reserve(instance->num_customer_);

    for (const auto& route : work.routes) {
        for (int pos = 1; pos < static_cast<int>(route.size()) - 1; ++pos) {
            const int prev = route[pos - 1];
            const int node = route[pos];
            const int next = route[pos + 1];
            const double score = 0.5 * (best_arc_cost[prev][node] + best_arc_cost[node][next]);
            candidates.push_back({node, score});
        }
    }

    const int n_remove = std::min(calc_destroy_count(), static_cast<int>(candidates.size()));
    vector<int> selected;
    selected.reserve(n_remove);

    while (static_cast<int>(selected.size()) < n_remove && !candidates.empty()) {
        std::sort(candidates.begin(), candidates.end(),
            [](const HistoryCandidate& lhs, const HistoryCandidate& rhs) { return lhs.score > rhs.score; });

        const int offset = static_cast<int>(pow(uniform_real_dist(random_engine), history_destroy_rand_factor) *
            static_cast<double>(candidates.size() - 1));
        selected.push_back(candidates[offset].customer);
        candidates[offset] = candidates.back();
        candidates.pop_back();
    }

    remove_customers_from_routes(work, selected);
}

void BasinSearch::apply_destroy(WorkingSolution& work, const DestroyMethod method) {
    switch (method) {
        case DestroyMethod::Random:
            destroy_random(work);
            break;
        case DestroyMethod::Geo:
            destroy_geo(work);
            break;
        case DestroyMethod::History:
            destroy_history(work);
            break;
    }
}

bool BasinSearch::find_best_insertion(const vector<int>& route, const int customer, int& best_pos, double& best_delta) const {
    if (route.size() < 2) return false;

    best_delta = std::numeric_limits<double>::max();
    best_pos = -1;

    for (int pos = 1; pos < static_cast<int>(route.size()); ++pos) {
        const int prev = route[pos - 1];
        const int next = route[pos];
        const double delta = instance->get_distance(prev, customer) +
                             instance->get_distance(customer, next) -
                             instance->get_distance(prev, next);
        if (delta < best_delta) {
            best_delta = delta;
            best_pos = pos;
        }
    }

    return best_pos != -1;
}

double BasinSearch::route_cost_for_new_customer(const int customer) const {
    return instance->get_distance(instance->depot_, customer) +
           instance->get_distance(customer, instance->depot_);
}

void BasinSearch::insert_customer(WorkingSolution& work, int route_idx, const int customer, const int insert_pos) const {
    if (route_idx == static_cast<int>(work.routes.size())) {
        work.routes.push_back({instance->depot_, instance->depot_});
        work.route_demands.push_back(0);
    }

    work.routes[route_idx].insert(work.routes[route_idx].begin() + insert_pos, customer);
    work.route_demands[route_idx] += instance->get_customer_demand_(customer);
}

bool BasinSearch::repair_regret2(WorkingSolution& work, const double randomized_factor) {
    while (!work.removed_customers.empty()) {
        bool has_single_option = false;
        double best_single_metric = std::numeric_limits<double>::max();
        double best_regret_metric = -std::numeric_limits<double>::max();

        int chosen_removed_idx = -1;
        int chosen_route_idx = -1;
        int chosen_insert_pos = -1;

        for (int idx = 0; idx < static_cast<int>(work.removed_customers.size()); ++idx) {
            const int customer = work.removed_customers[idx];
            const int demand = instance->get_customer_demand_(customer);

            double best_delta = std::numeric_limits<double>::max();
            double second_best_delta = std::numeric_limits<double>::max();
            int best_route_idx = -1;
            int best_insert_pos = -1;

            for (int route_idx = 0; route_idx < static_cast<int>(work.routes.size()); ++route_idx) {
                if (work.route_demands[route_idx] + demand > instance->max_vehicle_capa_) continue;

                int insert_pos = -1;
                double route_delta = std::numeric_limits<double>::max();
                if (!find_best_insertion(work.routes[route_idx], customer, insert_pos, route_delta)) continue;

                if (route_delta < best_delta) {
                    second_best_delta = best_delta;
                    best_delta = route_delta;
                    best_route_idx = route_idx;
                    best_insert_pos = insert_pos;
                } else if (route_delta < second_best_delta) {
                    second_best_delta = route_delta;
                }
            }

            if (static_cast<int>(work.routes.size()) < preprocessor->route_cap_) {
                const double new_route_delta = route_cost_for_new_customer(customer);
                if (new_route_delta < best_delta) {
                    second_best_delta = best_delta;
                    best_delta = new_route_delta;
                    best_route_idx = static_cast<int>(work.routes.size());
                    best_insert_pos = 1;
                } else if (new_route_delta < second_best_delta) {
                    second_best_delta = new_route_delta;
                }
            }

            if (best_route_idx == -1) continue;

            const double factor = randomized_factor > 1.0
                ? 1.0 + uniform_real_dist(random_engine) * (randomized_factor - 1.0)
                : 1.0;

            if (second_best_delta == std::numeric_limits<double>::max()) {
                const double metric = best_delta * factor;
                if (!has_single_option || metric < best_single_metric) {
                    has_single_option = true;
                    best_single_metric = metric;
                    chosen_removed_idx = idx;
                    chosen_route_idx = best_route_idx;
                    chosen_insert_pos = best_insert_pos;
                }
            } else if (!has_single_option) {
                const double metric = (second_best_delta - best_delta) * factor;
                if (metric > best_regret_metric) {
                    best_regret_metric = metric;
                    chosen_removed_idx = idx;
                    chosen_route_idx = best_route_idx;
                    chosen_insert_pos = best_insert_pos;
                }
            }
        }

        if (chosen_removed_idx == -1) {
            return false;
        }

        const int customer = work.removed_customers[chosen_removed_idx];
        insert_customer(work, chosen_route_idx, customer, chosen_insert_pos);
        work.removed_customers[chosen_removed_idx] = work.removed_customers.back();
        work.removed_customers.pop_back();
    }

    return true;
}

bool BasinSearch::apply_repair(WorkingSolution& work, const RepairMethod method) {
    switch (method) {
        case RepairMethod::Regret2:
            return repair_regret2(work, 1.0);
        case RepairMethod::Regret2Randomized:
            return repair_regret2(work, repair_rand_factor);
    }
    return false;
}

int BasinSearch::roulette_wheel_selection(const double* weights, const int count) {
    if (count <= 1) return 0;

    const double sum_weights = std::accumulate(weights, weights + count, 0.0);
    if (sum_weights <= EPSILON) {
        std::uniform_int_distribution<int> fallback_dist(0, count - 1);
        return fallback_dist(random_engine);
    }

    const double target = uniform_real_dist(random_engine) * sum_weights;
    double running_sum = 0.0;
    for (int idx = 0; idx < count - 1; ++idx) {
        running_sum += weights[idx];
        if (target <= running_sum) return idx;
    }

    return count - 1;
}

double BasinSearch::calc_score(const bool accepted, const bool improved, const bool new_best_upper) const {
    double score = 1.0;

    if (accepted) score = std::max(score, adaptive_score_accepted);
    if (improved) score = std::max(score, adaptive_score_improved);
    if (new_best_upper) score = std::max(score, adaptive_score_global_best);

    return score;
}

double BasinSearch::acceptance_deviation() const {
    double progress = 0.0;

    if (stop_criteria == 0) {
        progress = instance->get_evals() / preprocessor->max_evals_;
    } else if (preprocessor->max_exec_time_ > 0) {
        progress = duration.count() / static_cast<double>(preprocessor->max_exec_time_);
    }

    progress = std::clamp(progress, 0.0, 1.0);
    return std::max(0.0, start_deviation * (1.0 - progress));
}

bool BasinSearch::should_accept(const double candidate_upper) const {
    if (candidate_upper < stage_best_upper_cost - EPSILON) return true;

    const double deviation = acceptance_deviation();
    const double denom = std::max(candidate_upper, EPSILON);
    const double gap = (candidate_upper - stage_best_upper_cost) / denom;
    return gap < deviation - EPSILON;
}

void BasinSearch::write_csv_cost(std::ostream& os, const double value) {
    if (std::isnan(value)) {
        os << "nan";
    } else if (value > 1e6) {
        os << std::scientific << std::setprecision(3) << value << std::defaultfloat;
    } else {
        os << std::fixed << std::setprecision(3) << value << std::defaultfloat;
    }
}

void BasinSearch::log_event(const char* phase,
                            const long phase_iter,
                            const char* event,
                            const double upper_cost,
                            const double lower_cost,
                            const double value1,
                            const double value2,
                            const std::string& detail) {
    refresh_duration();

    log_events << cycle_idx << ","
               << phase << ","
               << phase_iter << ","
               << iter_global << ","
               << event << ",";
    write_csv_cost(log_events, upper_cost);
    log_events << ",";
    write_csv_cost(log_events, lower_cost);
    log_events << ",";
    write_csv_cost(log_events, value1);
    log_events << ",";
    write_csv_cost(log_events, value2);
    log_events << ",\"" << detail << "\","
               << std::fixed << std::setprecision(2) << instance->get_evals() << ","
               << duration.count()
               << "\n";
}

void BasinSearch::log_explore_iteration(const long removed_count,
                                        const bool candidate_built,
                                        const double candidate_upper_before_ls,
                                        const double candidate_upper_after_ls,
                                        const bool accepted,
                                        const bool improved,
                                        const bool new_best_upper) {
    refresh_duration();

    log_explore_trace << cycle_idx << ","
                      << explore_iter << ","
                      << iter_global << ","
                      << kDestroyLabels[last_destroy_idx] << ","
                      << kRepairLabels[last_repair_idx] << ","
                      << removed_count << ","
                      << static_cast<int>(candidate_built) << ",";

    write_csv_cost(log_explore_trace, candidate_upper_before_ls);
    log_explore_trace << ",";
    write_csv_cost(log_explore_trace, candidate_upper_after_ls);
    log_explore_trace << ","
                      << static_cast<int>(accepted) << ","
                      << static_cast<int>(improved) << ","
                      << static_cast<int>(new_best_upper) << ",";

    write_csv_cost(log_explore_trace, current->upper_cost);
    log_explore_trace << ",";
    write_csv_cost(log_explore_trace, stage_best_upper_cost);
    log_explore_trace << ",";
    write_csv_cost(log_explore_trace, global_best_upper->upper_cost);
    log_explore_trace << ",";

    const double pool_best_upper = promising_candidates.empty()
        ? std::numeric_limits<double>::quiet_NaN()
        : promising_candidates.front().solution->upper_cost;
    write_csv_cost(log_explore_trace, pool_best_upper);
    log_explore_trace << ","
                      << promising_candidates.size() << ","
                      << std::fixed << std::setprecision(6) << destroy_weights[last_destroy_idx] << ","
                      << std::fixed << std::setprecision(6) << repair_weights[last_repair_idx] << ","
                      << std::fixed << std::setprecision(6) << acceptance_deviation() << ","
                      << explore_idle_iter << ","
                      << std::fixed << std::setprecision(2) << instance->get_evals() << ","
                      << duration.count()
                      << "\n";
}

void BasinSearch::log_lahc_window(const long window_id,
                                  const long window_size,
                                  const long window_moves,
                                  const long window_follower_runs) {
    if (window_size <= 0) return;

    refresh_duration();

    Indicators metrics;
    calculate_statistical_indicators(history_list, metrics);
    const double ratio = static_cast<double>(window_moves) / static_cast<double>(window_size);

    log_lahc_trace << cycle_idx << ","
                   << window_id << ","
                   << lahc_iter << ","
                   << iter_global << ","
                   << window_size << ","
                   << window_moves << ","
                   << window_follower_runs << ",";

    write_csv_cost(log_lahc_trace, current->upper_cost);
    log_lahc_trace << ",";
    write_csv_cost(log_lahc_trace, last_basin_upper_cost);
    log_lahc_trace << ",";
    write_csv_cost(log_lahc_trace, global_best_upper->upper_cost);
    log_lahc_trace << ",";
    write_csv_cost(log_lahc_trace, global_best_lower->lower_cost);
    log_lahc_trace << ","
                   << lahc_idle_iter << ","
                   << std::fixed << std::setprecision(6) << ratio << ","
                   << std::fixed << std::setprecision(3) << metrics.min << ","
                   << std::fixed << std::setprecision(3) << metrics.max << ","
                   << std::fixed << std::setprecision(3) << metrics.avg << ","
                   << std::fixed << std::setprecision(3) << metrics.std << ","
                   << std::fixed << std::setprecision(2) << instance->get_evals() << ","
                   << duration.count()
                   << "\n";
}

void BasinSearch::update_arc_history(const Individual& ind) {
    for (int route_idx = 0; route_idx < ind.num_routes; ++route_idx) {
        const int length = ind.num_nodes_per_route[route_idx];
        for (int pos = 0; pos < length - 1; ++pos) {
            const int from = ind.routes[route_idx][pos];
            const int to = ind.routes[route_idx][pos + 1];
            best_arc_cost[from][to] = std::min(best_arc_cost[from][to], ind.upper_cost);
        }
    }
}

bool BasinSearch::solution_is_better(const Individual& lhs, const bool lhs_checked,
                                     const Individual& rhs, const bool rhs_checked) {
    if (lhs.upper_cost < rhs.upper_cost - EPSILON) return true;
    if (lhs.upper_cost > rhs.upper_cost + EPSILON) return false;

    if (lhs_checked && rhs_checked) {
        if (lhs.lower_cost < rhs.lower_cost - EPSILON) return true;
        if (lhs.lower_cost > rhs.lower_cost + EPSILON) return false;
    }

    return false;
}

bool BasinSearch::candidate_is_better(const BasinCandidate& lhs, const BasinCandidate& rhs) {
    if (solution_is_better(*lhs.solution, lhs.follower_checked, *rhs.solution, rhs.follower_checked)) return true;
    if (solution_is_better(*rhs.solution, rhs.follower_checked, *lhs.solution, lhs.follower_checked)) return false;
    return lhs.discovery_iter < rhs.discovery_iter;
}

void BasinSearch::consider_promising_candidate(const Individual& ind, const bool follower_checked) {
    BasinCandidate fresh(instance, preprocessor);
    *fresh.solution = ind;
    fresh.signature = build_upper_edge_signature(ind);
    fresh.follower_checked = follower_checked;
    fresh.discovery_iter = iter_global;

    for (auto& existing : promising_candidates) {
        const double similarity = calc_signature_similarity(fresh.signature, existing.signature);
        if (similarity >= kPoolDuplicateSimilarityThreshold - EPSILON) {
            if (candidate_is_better(fresh, existing)) {
                *existing.solution = *fresh.solution;
                existing.signature = fresh.signature;
                existing.follower_checked = fresh.follower_checked;
                existing.discovery_iter = fresh.discovery_iter;
            }
            return;
        }
    }

    promising_candidates.push_back(std::move(fresh));
    std::sort(promising_candidates.begin(), promising_candidates.end(), candidate_is_better);
    if (static_cast<int>(promising_candidates.size()) > promising_candidate_count) {
        promising_candidates.erase(promising_candidates.begin() + promising_candidate_count,
                                   promising_candidates.end());
    }
}

void BasinSearch::update_explored_basin_archive(const Individual& ind, const bool follower_checked) {
    ExploredBasinRep fresh(instance, preprocessor);
    *fresh.solution = ind;
    fresh.signature = build_upper_edge_signature(ind);
    fresh.follower_checked = follower_checked;
    fresh.completion_cycle = cycle_idx;

    for (auto it = explored_basin_archive.begin(); it != explored_basin_archive.end(); ++it) {
        const double similarity = calc_signature_similarity(fresh.signature, it->signature);
        if (similarity >= diversity_similarity_threshold - EPSILON) {
            if (solution_is_better(*fresh.solution, fresh.follower_checked, *it->solution, it->follower_checked)) {
                *it->solution = *fresh.solution;
                it->signature = fresh.signature;
                it->follower_checked = fresh.follower_checked;
            }
            it->completion_cycle = cycle_idx;

            ExploredBasinRep refreshed(std::move(*it));
            explored_basin_archive.erase(it);
            explored_basin_archive.push_back(std::move(refreshed));
            return;
        }
    }

    if (static_cast<int>(explored_basin_archive.size()) >= kExploredBasinArchiveSize) {
        explored_basin_archive.erase(explored_basin_archive.begin());
    }
    explored_basin_archive.push_back(std::move(fresh));
}

BasinSearch::BasinCandidate* BasinSearch::select_basin_candidate() {
    if (promising_candidates.empty()) return nullptr;

    std::sort(promising_candidates.begin(), promising_candidates.end(), candidate_is_better);

    if (explored_basin_archive.empty()) {
        last_archive_similarity = std::numeric_limits<double>::quiet_NaN();
        last_candidate_selection_mode = "best_upper";
        return &promising_candidates.front();
    }

    for (auto& basin_candidate : promising_candidates) {
        double max_similarity = 0.0;
        for (const auto& explored_basin : explored_basin_archive) {
            max_similarity = std::max(max_similarity,
                                      calc_signature_similarity(basin_candidate.signature, explored_basin.signature));
        }
        basin_candidate.max_similarity_to_archive = max_similarity;
    }

    auto diverse_it = std::find_if(promising_candidates.begin(), promising_candidates.end(),
        [&](const BasinCandidate& basin_candidate) {
            return basin_candidate.max_similarity_to_archive < diversity_similarity_threshold - EPSILON;
        });

    if (diverse_it != promising_candidates.end()) {
        last_archive_similarity = diverse_it->max_similarity_to_archive;
        last_candidate_selection_mode = "diverse";
        return &(*diverse_it);
    }

    last_archive_similarity = promising_candidates.front().max_similarity_to_archive;
    last_candidate_selection_mode = "fallback_front";
    return &promising_candidates.front();
}

std::vector<uint64_t> BasinSearch::build_upper_edge_signature(const Individual& ind) const {
    std::vector<uint64_t> signature;
    signature.reserve(instance->num_customer_ + ind.num_routes);

    for (int route_idx = 0; route_idx < ind.num_routes; ++route_idx) {
        const int length = ind.num_nodes_per_route[route_idx];
        for (int pos = 0; pos < length - 1; ++pos) {
            const int from = ind.routes[route_idx][pos];
            const int to = ind.routes[route_idx][pos + 1];
            const uint32_t a = static_cast<uint32_t>(std::min(from, to));
            const uint32_t b = static_cast<uint32_t>(std::max(from, to));
            signature.push_back((static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b));
        }
    }

    std::sort(signature.begin(), signature.end());
    signature.erase(std::unique(signature.begin(), signature.end()), signature.end());
    return signature;
}

double BasinSearch::calc_signature_similarity(const std::vector<uint64_t>& lhs_sig,
                                              const std::vector<uint64_t>& rhs_sig) {
    if (lhs_sig.empty() && rhs_sig.empty()) return 1.0;

    size_t intersection = 0;
    size_t i = 0;
    size_t j = 0;
    while (i < lhs_sig.size() && j < rhs_sig.size()) {
        if (lhs_sig[i] == rhs_sig[j]) {
            ++intersection;
            ++i;
            ++j;
        } else if (lhs_sig[i] < rhs_sig[j]) {
            ++i;
        } else {
            ++j;
        }
    }

    const size_t union_size = lhs_sig.size() + rhs_sig.size() - intersection;
    return union_size == 0 ? 1.0 : static_cast<double>(intersection) / static_cast<double>(union_size);
}

double BasinSearch::calc_edge_similarity(const Individual& lhs, const Individual& rhs) const {
    return calc_signature_similarity(build_upper_edge_signature(lhs),
                                     build_upper_edge_signature(rhs));
}

void BasinSearch::run_bootstrap_stage(Individual* bootstrap_seed) {
    explore_iter = 0L;
    explore_idle_iter = 0L;
    last_candidate_count = 0;

    std::vector<BasinCandidate> screen_pool;
    screen_pool.reserve(bootstrap_screen_pool_size);

    for (int seed_idx = 0; seed_idx < bootstrap_screen_pool_size && within_global_budget(); ++seed_idx) {
        BasinCandidate screened(instance, preprocessor);

        if (seed_idx == 0) {
            *screened.solution = *bootstrap_seed;
        } else {
            construct_random_seed(screened.solution.get());
        }

        const double upper_before_sweep = screened.solution->upper_cost;
        run_recorded_sweep_descent(screened.solution.get());

        screened.solution->lower_cost = std::numeric_limits<double>::max();
        screened.signature = build_upper_edge_signature(*screened.solution);
        screened.follower_checked = false;
        screened.discovery_iter = seed_idx;

        ++explore_iter;
        ++explore_total_iters;
        screen_pool.push_back(std::move(screened));

        if (enable_logging) {
            log_event("bootstrap", explore_iter, "bootstrap_screen_seed",
                      screen_pool.back().solution->upper_cost,
                      screen_pool.back().solution->lower_cost,
                      upper_before_sweep,
                      screen_pool.back().solution->upper_cost,
                      seed_idx == 0 ? "initial_seed" : "random_seed");
        }
    }

    if (screen_pool.empty()) {
        bootstrap_seed->lower_cost = std::numeric_limits<double>::max();
        last_candidate_count = 1;
        return;
    }

    std::sort(screen_pool.begin(), screen_pool.end(), candidate_is_better);

    if (enable_logging) {
        log_event("bootstrap", 0L, "bootstrap_screen_pool",
                  screen_pool.front().solution->upper_cost,
                  screen_pool.front().solution->lower_cost,
                  static_cast<double>(screen_pool.size()),
                  static_cast<double>(bootstrap_keep_count),
                  "two_phase_sweep");
    }

    const int shortlist_target = std::min(bootstrap_keep_count, static_cast<int>(screen_pool.size()));
    const int elite_keep_count = std::min(shortlist_target, calc_bootstrap_elite_keep_count(shortlist_target));

    std::vector<int> shortlist_indices;
    shortlist_indices.reserve(shortlist_target);
    std::vector<bool> selected(screen_pool.size(), false);

    for (int idx = 0; idx < elite_keep_count; ++idx) {
        selected[idx] = true;
        shortlist_indices.push_back(idx);

        if (enable_logging) {
            log_event("bootstrap", static_cast<long>(shortlist_indices.size()), "bootstrap_screen_selected",
                      screen_pool[idx].solution->upper_cost,
                      screen_pool[idx].solution->lower_cost,
                      static_cast<double>(idx + 1),
                      0.0,
                      "elite");
        }
    }

    const double best_upper = screen_pool.front().solution->upper_cost;
    const double worst_upper = screen_pool.back().solution->upper_cost;
    const double cost_span = std::max(worst_upper - best_upper, EPSILON);

    while (static_cast<int>(shortlist_indices.size()) < shortlist_target) {
        int best_idx = -1;
        double best_score = -std::numeric_limits<double>::infinity();
        double best_similarity = 0.0;

        for (int idx = 0; idx < static_cast<int>(screen_pool.size()); ++idx) {
            if (selected[idx]) continue;

            double max_similarity = 0.0;
            for (const int kept_idx : shortlist_indices) {
                max_similarity = std::max(max_similarity,
                                          calc_signature_similarity(screen_pool[idx].signature, screen_pool[kept_idx].signature));
            }

            const double quality_score = 1.0 - std::clamp((screen_pool[idx].solution->upper_cost - best_upper) / cost_span,
                                                          0.0, 1.0);
            const double diversity_score = shortlist_indices.empty() ? 1.0 : (1.0 - max_similarity);
            const double similarity_penalty = std::max(0.0, max_similarity - bootstrap_diversity_threshold);
            const double combined_score = kBootstrapQualityWeight * quality_score +
                                          kBootstrapDiversityWeight * diversity_score -
                                          kBootstrapSimilarityPenaltyWeight * similarity_penalty;

            const bool better_score = combined_score > best_score + EPSILON;
            const bool same_score = std::fabs(combined_score - best_score) <= EPSILON;
            const bool better_tie_break = best_idx < 0 ||
                (same_score && (candidate_is_better(screen_pool[idx], screen_pool[best_idx]) ||
                                (std::fabs(max_similarity - best_similarity) > EPSILON &&
                                 max_similarity < best_similarity)));

            if (better_score || better_tie_break) {
                best_idx = idx;
                best_score = combined_score;
                best_similarity = max_similarity;
            }
        }

        if (best_idx < 0) break;

        selected[best_idx] = true;
        shortlist_indices.push_back(best_idx);

        if (enable_logging) {
            log_event("bootstrap", static_cast<long>(shortlist_indices.size()), "bootstrap_screen_selected",
                      screen_pool[best_idx].solution->upper_cost,
                      screen_pool[best_idx].solution->lower_cost,
                      static_cast<double>(best_idx + 1),
                      best_similarity,
                      best_similarity > bootstrap_diversity_threshold + EPSILON ? "diverse_penalized" : "diverse_ranked");
        }
    }

    if (shortlist_indices.empty()) {
        shortlist_indices.push_back(0);
        selected[0] = true;
    }

    std::vector<BasinCandidate> shortlist;
    shortlist.reserve(shortlist_indices.size());
    for (const int idx : shortlist_indices) {
        shortlist.push_back(std::move(screen_pool[idx]));
    }

    *bootstrap_seed = *shortlist.front().solution;
    bootstrap_seed->lower_cost = std::numeric_limits<double>::max();
    last_candidate_count = static_cast<int>(shortlist.size());

    if (enable_logging) {
        log_event("bootstrap", static_cast<long>(last_candidate_count), "bootstrap_shortlist_ready",
                  bootstrap_seed->upper_cost,
                  bootstrap_seed->lower_cost,
                  static_cast<double>(screen_pool.size()),
                  static_cast<double>(shortlist.size()),
                  "two_phase_shortlist");
    }

    for (int idx = 0; idx < static_cast<int>(shortlist.size()) && within_global_budget(); ++idx) {
        const double upper_before_greedy = shortlist[idx].solution->upper_cost;
        run_recorded_greedy_descent(shortlist[idx].solution.get());
        shortlist[idx].solution->lower_cost = std::numeric_limits<double>::max();
        shortlist[idx].signature = build_upper_edge_signature(*shortlist[idx].solution);

        if (enable_logging) {
            log_event("bootstrap", static_cast<long>(idx + 1), "bootstrap_greedy_candidate",
                      shortlist[idx].solution->upper_cost,
                      shortlist[idx].solution->lower_cost,
                      upper_before_greedy,
                      shortlist[idx].solution->upper_cost,
                      "shortlist_candidate");
        }

        if (solution_is_better(*shortlist[idx].solution, false, *bootstrap_seed, false)) {
            *bootstrap_seed = *shortlist[idx].solution;
            bootstrap_seed->lower_cost = std::numeric_limits<double>::max();

            if (enable_logging) {
                log_event("bootstrap", static_cast<long>(idx + 1), "bootstrap_best_upper",
                          bootstrap_seed->upper_cost,
                          bootstrap_seed->lower_cost,
                          static_cast<double>(idx + 1),
                          bootstrap_seed->upper_cost,
                          "post_greedy");
            }
        }
    }

    if (enable_logging) {
        log_event("bootstrap", static_cast<long>(last_candidate_count), "bootstrap_stage_end",
                  bootstrap_seed->upper_cost,
                  bootstrap_seed->lower_cost,
                  static_cast<double>(screen_pool.size()),
                  static_cast<double>(shortlist.size()),
                  "seed_selected");
    }
}

void BasinSearch::run_alns_stage(const Individual& seed_solution) {
    reset_adaptive_state();

    *current = seed_solution;
    stage_best_upper_cost = current->upper_cost;
    explore_iter = 0L;
    explore_idle_iter = 0L;

    update_arc_history(*current);

    WorkingSolution work;

    while (within_global_budget() && explore_idle_iter < explore_idle_limit) {
        export_working_solution(current.get(), work);
        long removed_count_before_repair = 0L;

        last_destroy_idx = roulette_wheel_selection(destroy_weights.data(), kNumDestroyMethods);
        last_repair_idx = roulette_wheel_selection(repair_weights.data(), kNumRepairMethods);
        ++destroy_calls[last_destroy_idx];
        ++repair_calls[last_repair_idx];

        if (enable_logging) {
            const auto t0 = std::chrono::high_resolution_clock::now();
            apply_destroy(work, static_cast<DestroyMethod>(last_destroy_idx));
            destroy_time_sec[last_destroy_idx] += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        } else {
            apply_destroy(work, static_cast<DestroyMethod>(last_destroy_idx));
        }
        removed_count_before_repair = static_cast<long>(work.removed_customers.size());

        bool accepted = false;
        bool improved = false;
        bool new_best_upper = false;
        bool repaired = false;
        bool candidate_built = false;
        double candidate_upper_before_ls = std::numeric_limits<double>::quiet_NaN();
        double candidate_upper_after_ls = std::numeric_limits<double>::quiet_NaN();

        if (!work.removed_customers.empty()) {
            if (enable_logging) {
                const auto t0 = std::chrono::high_resolution_clock::now();
                repaired = apply_repair(work, static_cast<RepairMethod>(last_repair_idx));
                repair_time_sec[last_repair_idx] += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            } else {
                repaired = apply_repair(work, static_cast<RepairMethod>(last_repair_idx));
            }
        }

        if (repaired || work.removed_customers.empty()) {
            ++destroy_successes[last_destroy_idx];
            ++repair_successes[last_repair_idx];

            load_working_solution(candidate.get(), work);
            candidate_built = true;
            candidate_upper_before_ls = candidate->upper_cost;
            run_recorded_sweep_descent(candidate.get());

            const double candidate_upper = candidate->upper_cost;
            candidate_upper_after_ls = candidate_upper;
            const double prev_global_best_upper = global_best_upper->upper_cost;
            update_global_bests(*candidate, false);

            if (enable_logging && global_best_upper->upper_cost < prev_global_best_upper - EPSILON) {
                const std::string op_detail = std::string(kDestroyLabels[last_destroy_idx]) + "/" +
                                              std::string(kRepairLabels[last_repair_idx]);
                log_event("alns", explore_iter + 1L, "global_best_upper",
                          global_best_upper->upper_cost,
                          std::numeric_limits<double>::quiet_NaN(),
                          candidate_upper_before_ls,
                          candidate_upper_after_ls,
                          op_detail);
            }

            consider_promising_candidate(*candidate, false);

            accepted = should_accept(candidate_upper);
            if (accepted) {
                improved = candidate_upper < current->upper_cost - EPSILON;
                *current = *candidate;
                update_arc_history(*current);

                if (candidate_upper < stage_best_upper_cost - EPSILON) {
                    stage_best_upper_cost = candidate_upper;
                    new_best_upper = true;
                    explore_idle_iter = 0L;
                    if (enable_logging) {
                        const std::string op_detail = std::string(kDestroyLabels[last_destroy_idx]) + "/" +
                                                      std::string(kRepairLabels[last_repair_idx]);
                        log_event("alns", explore_iter + 1L, "stage_best_upper",
                                  stage_best_upper_cost,
                                  std::numeric_limits<double>::quiet_NaN(),
                                  static_cast<double>(promising_candidates.size()),
                                  candidate_upper_after_ls,
                                  op_detail);
                    }
                } else {
                    ++explore_idle_iter;
                }
            } else {
                ++explore_idle_iter;
            }
        } else {
            ++explore_idle_iter;
        }

        const double score = calc_score(accepted, improved, new_best_upper);
        destroy_weights[last_destroy_idx] = destroy_weights[last_destroy_idx] * adaptive_decay +
                                            score * (1.0 - adaptive_decay);
        repair_weights[last_repair_idx] = repair_weights[last_repair_idx] * adaptive_decay +
                                          score * (1.0 - adaptive_decay);

        ++explore_iter;
        ++explore_total_iters;
        ++iter_global;

        if (enable_logging) {
            log_explore_iteration(removed_count_before_repair,
                                  candidate_built,
                                  candidate_upper_before_ls,
                                  candidate_upper_after_ls,
                                  accepted,
                                  improved,
                                  new_best_upper);
        }
    }

    // The promising candidates theoretically are not empty, but just in case here
    if (promising_candidates.empty()) {
        consider_promising_candidate(*current, current->lower_cost < std::numeric_limits<double>::max() / 4.0);
    }
}

void BasinSearch::run_lahc_stage(const Individual& seed_solution) {
    *current = seed_solution;
    update_global_bests(*current, current->lower_cost < std::numeric_limits<double>::max() / 4.0);

    std::unique_ptr<Individual> basin_best = std::make_unique<Individual>(instance, preprocessor);
    *basin_best = *current;
    bool basin_best_is_checked = basin_best->lower_cost < std::numeric_limits<double>::max() / 4.0;

    for (long i = 0; i < history_length; ++i) {
        history_list[i] = current->upper_cost * history_noise(random_engine);
    }

    lahc_iter = 0L;
    lahc_idle_iter = 0L;
    ratio_successful_moves = 1.0;
    num_successful_moves_per_history = static_cast<double>(history_length);
    last_basin_upper_cost = basin_best->upper_cost;
    last_basin_lower_cost = basin_best->lower_cost;

    if (enable_logging) {
        log_event("lahc", 0L, "lahc_start",
                  current->upper_cost,
                  current->lower_cost,
                  static_cast<double>(history_length),
                  low_opt_trigger_margin,
                  "selected_candidate");
    }

    bool within_budget = true;
    long lahc_window_idx = 0L;
    long window_follower_runs = 0L;

    while (within_budget &&
           (lahc_iter < 100'000L || lahc_idle_iter < lahc_iter / 50) &&
           ratio_successful_moves > 0.001) {

        const double current_cost = current->upper_cost;
        const long v = lahc_iter % history_length;
        const double history_cost = history_list[v];

        if (v == 0L) {
            if (enable_logging && lahc_iter > 0L) {
                ++lahc_window_idx;
                log_lahc_window(lahc_window_idx,
                                history_length,
                                static_cast<long>(num_successful_moves_per_history),
                                window_follower_runs);
            }
            ratio_successful_moves = num_successful_moves_per_history / static_cast<double>(history_length);
            num_successful_moves_per_history = 0.0;
            window_follower_runs = 0L;
        }

        bool has_moved;
        if (enable_logging) {
            const auto t0 = std::chrono::high_resolution_clock::now();
            has_moved = leader->neighbourhood_explore(current.get(), history_cost);
            prof_lahc_neigh_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
            ++prof_lahc_neigh_calls;
        } else {
            has_moved = leader->neighbourhood_explore(current.get(), history_cost);
        }

        if (has_moved) num_successful_moves_per_history++;

        const double candidate_cost = current->upper_cost;
        if (candidate_cost < global_best_upper->upper_cost - EPSILON) {
            *global_best_upper = *current;
            if (enable_logging) {
                log_event("lahc", lahc_iter + 1L, "global_best_upper",
                          global_best_upper->upper_cost,
                          std::numeric_limits<double>::quiet_NaN(),
                          current_cost,
                          candidate_cost,
                          "lahc_move");
            }
        }
        if (candidate_cost < basin_best->upper_cost - EPSILON) {
            *basin_best = *current;
            basin_best_is_checked = basin_best->lower_cost < std::numeric_limits<double>::max() / 4.0;
        }

        lahc_idle_iter = candidate_cost >= current_cost ? lahc_idle_iter + 1 : 0;
        history_list[v] = std::min(candidate_cost, history_cost);

        ++lahc_iter;
        ++lahc_total_iters;
        ++iter_global;

        if (has_moved && candidate_cost < global_best_upper->upper_cost * low_opt_trigger_margin) {
            const double prev_global_best_lower = global_best_lower->lower_cost;
            run_follower_and_update(current.get());
            ++window_follower_runs;
            if (enable_logging) {
                if (global_best_lower->lower_cost < prev_global_best_lower - EPSILON) {
                    log_event("lahc", lahc_iter, "global_best_lower",
                              current->upper_cost,
                              current->lower_cost,
                              basin_best->upper_cost,
                              basin_best->lower_cost,
                              "follower_update");
                }
            }
            if (std::abs(current->upper_cost - basin_best->upper_cost) <= EPSILON ||
                !basin_best_is_checked) {
                *basin_best = *current;
                basin_best_is_checked = true;
                last_basin_upper_cost = basin_best->upper_cost;
                last_basin_lower_cost = basin_best->lower_cost;
            }
        }

        within_budget = within_global_budget();
    }

    update_explored_basin_archive(*basin_best, basin_best_is_checked);

    last_basin_upper_cost = basin_best->upper_cost;
    last_basin_lower_cost = basin_best->lower_cost;

    if (enable_logging && lahc_iter > 0L) {
        const long final_window_size = (lahc_iter % history_length == 0L)
            ? history_length
            : (lahc_iter % history_length);
        ratio_successful_moves = static_cast<double>(num_successful_moves_per_history) /
                                 static_cast<double>(final_window_size);

        ++lahc_window_idx;
        log_lahc_window(lahc_window_idx,
                        final_window_size,
                        static_cast<long>(num_successful_moves_per_history),
                        window_follower_runs);
    }

    if (enable_logging) {
        log_event("lahc", lahc_iter, "lahc_end",
                  basin_best->upper_cost,
                  basin_best->lower_cost,
                  global_best_upper->upper_cost,
                  global_best_lower->lower_cost,
                  "basin_complete");
    }
}

void BasinSearch::run_heuristic() {
    if (cycle_idx == 1L) {
        explore_iter = 0L;
        explore_idle_iter = 0L;
        last_candidate_count = 1;
        last_candidate_selection_mode = "bootstrap_two_phase";
        last_archive_similarity = std::numeric_limits<double>::quiet_NaN();

        if (within_global_budget()) {
            run_bootstrap_stage(current.get());
        }

        update_global_bests(*current, false);
        last_selected_upper_cost = current->upper_cost;
        last_selected_lower_cost = current->lower_cost;
        last_basin_upper_cost = current->upper_cost;
        last_basin_lower_cost = current->lower_cost;

        if (enable_logging) {
            log_event("cycle", 0L, "candidate_selected",
                      last_selected_upper_cost,
                      last_selected_lower_cost,
                      static_cast<double>(last_candidate_count),
                      last_archive_similarity,
                      last_candidate_selection_mode);
        }

        if (within_global_budget()) {
            run_lahc_stage(*current);
        }

        if (enable_logging) {
            log_event("cycle", 0L, "cycle_end",
                      last_basin_upper_cost,
                      last_basin_lower_cost,
                      global_best_upper->upper_cost,
                      global_best_lower->lower_cost,
                      last_seed_label);
            refresh_duration();
            flush_row_into_evol_log();
        }
        return;
    }

    run_alns_stage(*current);

    last_candidate_count = static_cast<int>(promising_candidates.size());

    BasinCandidate* selected_candidate = select_basin_candidate();
    if (selected_candidate == nullptr) return;

    last_selected_upper_cost = selected_candidate->solution->upper_cost;
    last_selected_lower_cost = selected_candidate->solution->lower_cost;

    if (enable_logging) {
        log_event("cycle", 0L, "candidate_selected",
                  last_selected_upper_cost,
                  last_selected_lower_cost,
                  static_cast<double>(last_candidate_count),
                  last_archive_similarity,
                  last_candidate_selection_mode);
    }

    if (within_global_budget()) {
        const double selected_upper_before_greedy = selected_candidate->solution->upper_cost;
        run_recorded_greedy_descent(selected_candidate->solution.get());

        selected_candidate->solution->lower_cost = std::numeric_limits<double>::max();
        update_global_bests(*selected_candidate->solution, false);

        last_selected_upper_cost = selected_candidate->solution->upper_cost;
        last_selected_lower_cost = selected_candidate->solution->lower_cost;

        if (enable_logging) {
            log_event("cycle", 0L, "candidate_greedy",
                      selected_candidate->solution->upper_cost,
                      selected_candidate->solution->lower_cost,
                      selected_upper_before_greedy,
                      selected_candidate->solution->upper_cost,
                      "selected_candidate");
        }

        run_lahc_stage(*selected_candidate->solution);
    }

    if (enable_logging) {
        log_event("cycle", 0L, "cycle_end",
                  last_basin_upper_cost,
                  last_basin_lower_cost,
                  global_best_upper->upper_cost,
                  global_best_lower->lower_cost,
                  last_seed_label);
        refresh_duration();
        flush_row_into_evol_log();
    }
}

double BasinSearch::run() {
    start = std::chrono::high_resolution_clock::now();
    duration = std::chrono::duration<double>::zero();
    iter_global = 0L;
    cycle_idx = 0L;
    guided_restart_count = 0L;
    random_restart_count = 0L;
    explore_total_iters = 0L;
    lahc_total_iters = 0L;
    prof_seed_sec = 0.0;
    prof_leader_greedy_sec = 0.0;
    prof_lahc_neigh_sec = 0.0;
    prof_follower_run_sec = 0.0;
    prof_follower_refine_sec = 0.0;
    prof_lahc_neigh_calls = 0L;
    prof_follower_run_calls = 0L;
    explored_basin_archive.clear();
    last_archive_similarity = std::numeric_limits<double>::quiet_NaN();

    if (enable_logging) {
        open_log_for_evolution();
    }

    while (within_global_budget()) {
        initialize_heuristic();
        run_heuristic();
    }

    if (global_best_lower->lower_cost >= std::numeric_limits<double>::max() / 4.0) {
        *global_best_lower = *global_best_upper;
    }

    if (preprocessor->params.enable_final_refinement) {
        if (enable_logging) {
            const auto t0 = std::chrono::high_resolution_clock::now();
            follower->refine(global_best_lower.get());
            prof_follower_refine_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        } else {
            follower->refine(global_best_lower.get());
        }
    } else {
        follower->run_with_variables(global_best_lower.get());
    }

    if (enable_logging) {
        close_log_for_evolution();
        save_log_for_solution();
        save_log_for_profile();
    }

    return global_best_lower->lower_cost;
}

void BasinSearch::open_log_for_evolution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    std::error_code remove_error;
    fs::remove(directory / ("evols." + instance->instance_name_ + ".csv"), remove_error);

    const string file_name = "cycle_summary.csv";
    log_evolution.open(directory / file_name);
    log_evolution << "cycle,seed,iter_global,explore_iters,lahc_iters,candidates,global_best_lower,global_best_upper,"
                     "selected_upper,selected_lower,basin_upper,basin_lower,archive_similarity,ratio_moves,evals,time\n";

    const string explore_trace_name = "explore_trace." + instance->instance_name_ + ".csv";
    log_explore_trace.open(directory / explore_trace_name);
    log_explore_trace << "cycle,explore_iter,iter_global,destroy,repair,removed_count,candidate_built,"
                         "candidate_upper_before_ls,candidate_upper_after_ls,accepted,improved,new_stage_best,"
                         "current_upper,stage_best_upper,global_best_upper,pool_best_upper,pool_size,"
                         "destroy_weight,repair_weight,deviation,idle,evals,time\n";

    const string lahc_trace_name = "lahc_trace." + instance->instance_name_ + ".csv";
    log_lahc_trace.open(directory / lahc_trace_name);
    log_lahc_trace << "cycle,window_id,lahc_iter,iter_global,window_size,window_moves,window_follower_runs,"
                      "current_upper,basin_best_upper,global_best_upper,global_best_lower,idle_iter,"
                      "ratio_moves,history_min,history_max,history_avg,history_std,evals,time\n";

    const string events_name = "events.csv";
    log_events.open(directory / events_name);
    log_events << "cycle,phase,phase_iter,iter_global,event,upper_cost,lower_cost,value1,value2,detail,evals,time\n";
}

void BasinSearch::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.clear();
    log_evolution.close();
    log_explore_trace.close();
    log_lahc_trace.close();
    log_events.close();
}

void BasinSearch::flush_row_into_evol_log() {
    oss_row_evol << cycle_idx << ","
                 << last_seed_label << ","
                 << iter_global << ","
                 << explore_iter << ","
                 << lahc_iter << ","
                 << last_candidate_count << ",";

    write_csv_cost(oss_row_evol, global_best_lower->lower_cost);
    oss_row_evol << ",";
    write_csv_cost(oss_row_evol, global_best_upper->upper_cost);
    oss_row_evol << ",";
    write_csv_cost(oss_row_evol, last_selected_upper_cost);
    oss_row_evol << ",";
    write_csv_cost(oss_row_evol, last_selected_lower_cost);
    oss_row_evol << ",";
    write_csv_cost(oss_row_evol, last_basin_upper_cost);
    oss_row_evol << ",";
    write_csv_cost(oss_row_evol, last_basin_lower_cost);
    oss_row_evol << ",";
    write_csv_cost(oss_row_evol, last_archive_similarity);
    oss_row_evol << ","
                 << std::fixed << std::setprecision(6) << ratio_successful_moves << ","
                 << std::fixed << std::setprecision(2) << instance->get_evals() << ","
                 << duration.count()
                 << "\n";
}

void BasinSearch::save_log_for_solution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "solution." + instance->instance_name_ + ".txt";
    log_solution.open(directory / file_name);
    log_solution << std::fixed << std::setprecision(5) << global_best_lower->lower_cost << std::endl;
    for (int i = 0; i < follower->num_routes; ++i) {
        for (int j = 0; j < follower->lower_num_nodes_per_route[i]; ++j) {
            log_solution << follower->lower_routes[i][j] << ",";
        }
        log_solution << std::endl;
    }
    log_solution.close();
}

void BasinSearch::save_log_for_profile() const {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "profile." + instance->instance_name_ + ".txt";
    std::ofstream log_profile(directory / file_name);

    const double destroy_total = std::accumulate(destroy_time_sec.begin(), destroy_time_sec.end(), 0.0);
    const double repair_total = std::accumulate(repair_time_sec.begin(), repair_time_sec.end(), 0.0);
    const double measured_total = prof_seed_sec + prof_leader_greedy_sec + prof_lahc_neigh_sec +
                                  prof_follower_run_sec + prof_follower_refine_sec +
                                  destroy_total + repair_total;

    log_profile << "basin_search_profile\n";
    log_profile << "cycles=" << cycle_idx << "\n";
    log_profile << "iter_global=" << iter_global << "\n";
    log_profile << "guided_restarts=" << guided_restart_count << "\n";
    log_profile << "random_restarts=" << random_restart_count << "\n";
    log_profile << "explore_total_iters=" << explore_total_iters << "\n";
    log_profile << "lahc_total_iters=" << lahc_total_iters << "\n";
    log_profile << "best_upper_cost=" << std::fixed << std::setprecision(6) << global_best_upper->upper_cost << "\n";
    log_profile << "best_lower_cost=" << std::fixed << std::setprecision(6) << global_best_lower->lower_cost << "\n";
    log_profile << "diversity_threshold=" << std::fixed << std::setprecision(6) << diversity_similarity_threshold << "\n";
    log_profile << "bootstrap_screen_pool_size=" << bootstrap_screen_pool_size << "\n";
    log_profile << "bootstrap_keep_count=" << bootstrap_keep_count << "\n";
    log_profile << "bootstrap_diversity_threshold=" << std::fixed << std::setprecision(6) << bootstrap_diversity_threshold << "\n";
    log_profile << "bootstrap_pool_source=" << (preprocessor->params.basin_bootstrap_pool_overridden ? "manual" : "adaptive") << "\n";
    log_profile << "bootstrap_keep_source=" << (preprocessor->params.basin_bootstrap_keep_overridden ? "manual" : "adaptive") << "\n";
    log_profile << "bootstrap_diversity_source=" << (preprocessor->params.basin_bootstrap_diversity_overridden ? "manual" : "adaptive") << "\n";
    log_profile << "explored_basin_archive_size=" << kExploredBasinArchiveSize << "\n";
    log_profile << "\n";

    auto write_component_row = [&](const char* label, const double time_sec, const long calls) {
        const double share_pct = measured_total > 0.0 ? (100.0 * time_sec / measured_total) : 0.0;
        const double avg_ms_per_call = calls > 0 ? (1e3 * time_sec / static_cast<double>(calls)) : 0.0;
        log_profile << std::left << std::setw(22) << label
                    << std::right
                    << std::setw(14) << std::fixed << std::setprecision(6) << time_sec
                    << std::setw(12) << calls
                    << std::setw(16) << std::fixed << std::setprecision(3) << avg_ms_per_call
                    << std::setw(14) << std::fixed << std::setprecision(3) << share_pct
                    << "\n";
    };

    log_profile << std::left
                << std::setw(22) << "component"
                << std::right
                << std::setw(14) << "time_sec"
                << std::setw(12) << "calls"
                << std::setw(16) << "avg_ms/call"
                << std::setw(14) << "share(%)"
                << "\n";
    log_profile << std::string(78, '-') << "\n";
    write_component_row("seed_init", prof_seed_sec, random_restart_count);
    write_component_row("leader_greedy", prof_leader_greedy_sec, explore_total_iters);
    write_component_row("explore_destroy", destroy_total, std::accumulate(destroy_calls.begin(), destroy_calls.end(), 0L));
    write_component_row("explore_repair", repair_total, std::accumulate(repair_calls.begin(), repair_calls.end(), 0L));
    write_component_row("lahc_neigh", prof_lahc_neigh_sec, prof_lahc_neigh_calls);
    write_component_row("follower_run", prof_follower_run_sec, prof_follower_run_calls);
    write_component_row("follower_refine", prof_follower_refine_sec, 1L);
    log_profile << "\n";

    log_profile << "destroy_method_profile\n";
    log_profile << std::left
                << std::setw(24) << "method"
                << std::right
                << std::setw(12) << "weight"
                << std::setw(10) << "calls"
                << std::setw(10) << "moves"
                << std::setw(14) << "move_rate(%)"
                << std::setw(14) << "time_sec"
                << std::setw(16) << "avg_ms/call"
                << "\n";
    log_profile << std::string(100, '-') << "\n";
    for (int idx = 0; idx < kNumDestroyMethods; ++idx) {
        const long calls = destroy_calls[idx];
        const long successes = destroy_successes[idx];
        const double rate = calls > 0 ? (100.0 * static_cast<double>(successes) / static_cast<double>(calls)) : 0.0;
        const double avg_ms = calls > 0 ? (1e3 * destroy_time_sec[idx] / static_cast<double>(calls)) : 0.0;

        log_profile << std::left << std::setw(24) << kDestroyLabels[idx]
                    << std::right
                    << std::setw(12) << std::fixed << std::setprecision(3) << destroy_weights[idx]
                    << std::setw(10) << calls
                    << std::setw(10) << successes
                    << std::setw(14) << std::fixed << std::setprecision(3) << rate
                    << std::setw(14) << std::fixed << std::setprecision(6) << destroy_time_sec[idx]
                    << std::setw(16) << std::fixed << std::setprecision(3) << avg_ms
                    << "\n";
    }
    log_profile << "\n";

    log_profile << "repair_method_profile\n";
    log_profile << std::left
                << std::setw(24) << "method"
                << std::right
                << std::setw(12) << "weight"
                << std::setw(10) << "calls"
                << std::setw(10) << "moves"
                << std::setw(14) << "move_rate(%)"
                << std::setw(14) << "time_sec"
                << std::setw(16) << "avg_ms/call"
                << "\n";
    log_profile << std::string(100, '-') << "\n";
    for (int idx = 0; idx < kNumRepairMethods; ++idx) {
        const long calls = repair_calls[idx];
        const long successes = repair_successes[idx];
        const double rate = calls > 0 ? (100.0 * static_cast<double>(successes) / static_cast<double>(calls)) : 0.0;
        const double avg_ms = calls > 0 ? (1e3 * repair_time_sec[idx] / static_cast<double>(calls)) : 0.0;

        log_profile << std::left << std::setw(24) << kRepairLabels[idx]
                    << std::right
                    << std::setw(12) << std::fixed << std::setprecision(3) << repair_weights[idx]
                    << std::setw(10) << calls
                    << std::setw(10) << successes
                    << std::setw(14) << std::fixed << std::setprecision(3) << rate
                    << std::setw(14) << std::fixed << std::setprecision(6) << repair_time_sec[idx]
                    << std::setw(16) << std::fixed << std::setprecision(3) << avg_ms
                    << "\n";
    }
    log_profile << "\n";

    leader->write_operator_profile(log_profile);
}
