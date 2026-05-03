//
// Created by Codex on 28/04/2026.
//

#include "bma.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>

namespace fs = std::filesystem;

namespace {

constexpr int kDiagnosticTopK = 3;

}

Bma::Bma(const int seed, Case* instance, Preprocessor* preprocessor)
    : HeuristicInterface("BMA", seed, instance, preprocessor) {
    enable_logging = preprocessor->params.enable_logging;
    stop_criteria = preprocessor->params.stop_criteria;

    generation = 0L;
    iter_global = 0L;
    follower_triggers = 0L;
    local_search_calls = 0L;
    low_opt_trigger_margin = preprocessor->params.low_opt_trigger_margin;
    population_size = std::max(2, preprocessor->params.bma_population_size);
    elite_ratio = std::max(0.0, preprocessor->params.bma_elite_ratio);
    elite_survival_ratio = std::max(0.0, preprocessor->params.bma_survival_ratio);
    immigrant_ratio = std::max(0.0, preprocessor->params.bma_immigrant_ratio);
    elite_immigrant_child_ratio = std::max(0.0, preprocessor->params.bma_elite_immigrant_ratio);
    mutation_rate = std::clamp(preprocessor->params.bma_mutation_rate, 0.0, 1.0);
    local_search_coverage_factor = std::max(0.0, preprocessor->params.bma_local_search_coverage_factor);
    deep_intensify_ratio = std::max(0.0, preprocessor->params.bma_deep_intensify_ratio);
    local_search_idle_min = std::max(1, preprocessor->params.bma_local_search_idle_min);
    local_search_idle_max = std::max(local_search_idle_min, preprocessor->params.bma_local_search_idle_max);
    preprocessor->route_cap_ = std::max(1, std::min(preprocessor->route_cap_, 3 * instance->num_vehicle_));

    global_best_upper = std::make_unique<Individual>(instance, preprocessor);
    global_best_lower = std::make_unique<Individual>(instance, preprocessor);
    global_best_upper->upper_cost = std::numeric_limits<double>::max();
    global_best_lower->upper_cost = std::numeric_limits<double>::max();
    global_best_lower->lower_cost = std::numeric_limits<double>::max();

    initializer = new Initializer(random_engine, instance, preprocessor);
    leader = new LeaderMemetic(random_engine, instance, preprocessor);
    follower = new Follower(instance, preprocessor);

    last_population_best_upper = std::numeric_limits<double>::max();
    last_population_best_lower = std::numeric_limits<double>::max();
    reset_generation_diagnostics();
    diagnostic_generation_count = 0L;
    diagnostic_unique_chromosome_ratio_sum = 0.0;
    diagnostic_light_offspring_improved_ratio_sum = 0.0;
    diagnostic_topk_run_refine_rel_gap_sum = 0.0;
    diagnostic_topk_run_refine_sample_count = 0L;
    elite_chromosomes_buffer.reserve(std::max(2, population_size));
    elite_parent_upper_buffer.reserve(std::max(2, population_size));
    immigrant_chromosomes_buffer.reserve(std::max(1, population_size));
    survivor_chromosomes_buffer.reserve(std::max(1, population_size));
    survivor_buffer.reserve(std::max(1, population_size));
    for (int i = 0; i < population_size; ++i) {
        survivor_buffer.push_back(std::make_unique<Individual>(instance, preprocessor));
    }
    crossover_child_buffer.reserve(instance->num_customer_);
    crossover_used_buffer.resize(instance->problem_size_, 0);
    decoded_routes_buffer.reserve(preprocessor->route_cap_);
    decoded_demands_buffer.reserve(preprocessor->route_cap_);
    offspring_parent_best_upper_buffer.reserve(std::max(1, population_size));
    offspring_needs_light_eval_buffer.reserve(std::max(1, population_size));
    diagnostic_individual_buffer = std::make_unique<Individual>(instance, preprocessor);
}

Bma::~Bma() {
    delete initializer;
    delete leader;
    delete follower;
}

double Bma::run() {
    start = std::chrono::high_resolution_clock::now();
    duration = std::chrono::duration<double>::zero();
    generation = 0L;
    iter_global = 0L;
    follower_triggers = 0L;
    local_search_calls = 0L;
    last_population_best_upper = std::numeric_limits<double>::max();
    last_population_best_lower = std::numeric_limits<double>::max();
    reset_generation_diagnostics();
    diagnostic_generation_count = 0L;
    diagnostic_unique_chromosome_ratio_sum = 0.0;
    diagnostic_light_offspring_improved_ratio_sum = 0.0;
    diagnostic_topk_run_refine_rel_gap_sum = 0.0;
    diagnostic_topk_run_refine_sample_count = 0L;

    if (enable_logging) {
        open_log_for_evolution();
    }

    initialize_heuristic();
    run_heuristic();
    ensure_global_lower_available();

    if (preprocessor->params.enable_final_refinement) {
        follower->refine(global_best_lower.get());
    } else {
        follower->run_with_variables(global_best_lower.get());
    }

    if (enable_logging) {
        flush_row_into_evol_log();
        close_log_for_evolution();
        save_log_for_solution();
        save_log_for_profile();
    }

    return global_best_lower->lower_cost;
}

void Bma::initialize_heuristic() {
    population.clear();
    population.reserve(population_size);
    seed_initial_population();
    offspring_parent_best_upper_buffer.assign(population.size(), std::numeric_limits<double>::max());
    offspring_needs_light_eval_buffer.assign(population.size(), 0);
}

void Bma::run_heuristic() {
    while (!population.empty() && within_global_budget()) {
        intensify_population();

        if (enable_logging) {
            flush_row_into_evol_log();
        }

        if (!within_global_budget()) {
            break;
        }

        breed_next_population();
        ++generation;
        ++iter_global;
    }
}

void Bma::refresh_duration() {
    duration = std::chrono::high_resolution_clock::now() - start;
}

bool Bma::within_global_budget() {
    if (stop_criteria == 1 || enable_logging) {
        refresh_duration();
    }
    return stop_criteria == 0 ? !stop_criteria_max_evals() : !stop_criteria_max_exec_time(duration);
}

void Bma::seed_initial_population() {
    for (int i = 0; i < population_size && within_global_budget(); ++i) {
        const std::vector<std::vector<int>> routes = initializer->routes_constructor_with_split();
        auto ind = std::make_unique<Individual>(
            instance,
            preprocessor,
            routes,
            instance->compute_total_distance(routes),
            instance->compute_demand_sum_per_route(routes)
        );
        update_global_upper(*ind);
        population.push_back(std::move(ind));
    }

    if (!population.empty()) {
        last_population_best_upper = population.front()->upper_cost;
    }
}

void Bma::intensify_population() {
    last_population_best_upper = std::numeric_limits<double>::max();
    last_population_best_lower = std::numeric_limits<double>::max();
    reset_generation_diagnostics();

    for (size_t idx = 0; idx < population.size(); ++idx) {
        auto& ind = population[idx];
        if (!within_global_budget()) {
            break;
        }
        ++local_search_calls;
        leader->light_descent(ind.get());
        ind->lower_cost = std::numeric_limits<double>::max();
        update_global_upper(*ind);

        if (idx < offspring_needs_light_eval_buffer.size() && offspring_needs_light_eval_buffer[idx]) {
            ++last_light_offspring_count;
            if (idx < offspring_parent_best_upper_buffer.size() &&
                ind->upper_cost < offspring_parent_best_upper_buffer[idx] - EPSILON) {
                ++last_light_offspring_improved_count;
            }
            offspring_needs_light_eval_buffer[idx] = 0;
            offspring_parent_best_upper_buffer[idx] = std::numeric_limits<double>::max();
        }
    }

    if (last_light_offspring_count > 0) {
        last_light_offspring_improved_ratio = static_cast<double>(last_light_offspring_improved_count) /
                                             static_cast<double>(last_light_offspring_count);
    }

    sort_population_by_upper();

    const int deep_count = std::max(
        1,
        static_cast<int>(std::ceil(deep_intensify_ratio * static_cast<double>(population.size()))));

    for (int i = 0; i < deep_count && i < static_cast<int>(population.size()); ++i) {
        if (!within_global_budget()) {
            break;
        }
        intensify_individual(population[i].get());
    }

    sort_population_lower_aware();
    finalize_generation_diagnostics();

    for (const auto& ind : population) {
        last_population_best_upper = std::min(last_population_best_upper, ind->upper_cost);
        if (ind->lower_cost < last_population_best_lower) {
            last_population_best_lower = ind->lower_cost;
        }
    }
}

void Bma::reset_generation_diagnostics() {
    last_unique_chromosome_count = 0;
    last_unique_chromosome_ratio = 0.0;
    last_light_offspring_count = 0;
    last_light_offspring_improved_count = 0;
    last_light_offspring_improved_ratio = 0.0;
    last_topk_run_refine_gap_avg = -1.0;
    last_topk_run_refine_gap_max = -1.0;
    last_topk_run_refine_rel_gap_avg = -1.0;
}

int Bma::count_unique_chromosomes() const {
    std::vector<std::vector<int>> unique_chromosomes;
    unique_chromosomes.reserve(population.size());
    for (const auto& ind : population) {
        std::vector<int> chromosome = ind->get_chromosome();
        const bool is_duplicate = std::any_of(
            unique_chromosomes.begin(), unique_chromosomes.end(),
            [&](const std::vector<int>& existing) { return existing == chromosome; });
        if (!is_duplicate) {
            unique_chromosomes.push_back(std::move(chromosome));
        }
    }
    return static_cast<int>(unique_chromosomes.size());
}

void Bma::evaluate_topk_run_refine_gap() {
    last_topk_run_refine_gap_avg = -1.0;
    last_topk_run_refine_gap_max = -1.0;
    last_topk_run_refine_rel_gap_avg = -1.0;

    const int sample_limit = std::min(kDiagnosticTopK, static_cast<int>(population.size()));
    if (sample_limit <= 0) {
        return;
    }

    double gap_sum = 0.0;
    double gap_max = 0.0;
    double rel_gap_sum = 0.0;
    int valid_samples = 0;

    for (int i = 0; i < sample_limit; ++i) {
        *diagnostic_individual_buffer = *population[i];

        double run_lower = population[i]->lower_cost;
        if (!has_valid_lower_cost(*population[i])) {
            follower->run(diagnostic_individual_buffer.get());
            run_lower = diagnostic_individual_buffer->lower_cost;
        }

        if (run_lower >= static_cast<double>(INFEASIBLE) - EPSILON) {
            continue;
        }

        follower->refine(diagnostic_individual_buffer.get());
        const double refine_lower = diagnostic_individual_buffer->lower_cost;
        if (refine_lower >= static_cast<double>(INFEASIBLE) - EPSILON) {
            continue;
        }

        const double gap = run_lower - refine_lower;
        gap_sum += gap;
        gap_max = std::max(gap_max, gap);
        rel_gap_sum += run_lower > EPSILON ? gap / run_lower : 0.0;
        ++valid_samples;
    }

    if (valid_samples == 0) {
        return;
    }

    last_topk_run_refine_gap_avg = gap_sum / static_cast<double>(valid_samples);
    last_topk_run_refine_gap_max = gap_max;
    last_topk_run_refine_rel_gap_avg = rel_gap_sum / static_cast<double>(valid_samples);
}

void Bma::finalize_generation_diagnostics() {
    if (!enable_logging) {
        return;
    }

    last_unique_chromosome_count = count_unique_chromosomes();
    if (!population.empty()) {
        last_unique_chromosome_ratio = static_cast<double>(last_unique_chromosome_count) /
                                       static_cast<double>(population.size());
    }

    evaluate_topk_run_refine_gap();

    ++diagnostic_generation_count;
    diagnostic_unique_chromosome_ratio_sum += last_unique_chromosome_ratio;
    diagnostic_light_offspring_improved_ratio_sum += last_light_offspring_improved_ratio;
    if (last_topk_run_refine_rel_gap_avg >= 0.0) {
        diagnostic_topk_run_refine_rel_gap_sum += last_topk_run_refine_rel_gap_avg;
        ++diagnostic_topk_run_refine_sample_count;
    }
}

void Bma::sort_population_by_upper() {
    std::sort(population.begin(), population.end(),
        [](const std::unique_ptr<Individual>& lhs, const std::unique_ptr<Individual>& rhs) {
            if (std::abs(lhs->upper_cost - rhs->upper_cost) > EPSILON) {
                return lhs->upper_cost < rhs->upper_cost;
            }
            return lhs->num_routes < rhs->num_routes;
        });
}

void Bma::sort_population_lower_aware() {
    std::sort(population.begin(), population.end(), &Bma::lower_aware_less);
}

void Bma::intensify_individual(Individual* ind) {
    const int stagnation_limit = std::clamp(
        static_cast<int>(std::ceil(
            local_search_coverage_factor * static_cast<double>(instance->num_vehicle_) / 7.0)),
        local_search_idle_min,
        local_search_idle_max);

    search_individual(ind, std::numeric_limits<int>::max(), stagnation_limit);
}

void Bma::search_individual(Individual* ind, const int move_budget, const int stagnation_limit) {
    update_global_upper(*ind);

    int failed_sweeps = 0;
    int accepted_moves = 0;
    while (within_global_budget()) {
        if (failed_sweeps >= stagnation_limit || accepted_moves >= move_budget) {
            break;
        }

        ++local_search_calls;
        const bool has_moved = leader->neighbourhood_explore(ind, ind->upper_cost);
        if (!has_moved) {
            ++failed_sweeps;
            continue;
        }

        failed_sweeps = 0;
        ++accepted_moves;
        ind->lower_cost = std::numeric_limits<double>::max();
        update_global_upper(*ind);

        if (ind->upper_cost < global_best_upper->upper_cost * low_opt_trigger_margin) {
            follower->run(ind);
            ++follower_triggers;
            update_global_lower(*ind);
        }
    }
}

bool Bma::has_valid_lower_cost(const Individual& ind) {
    return ind.lower_cost < std::numeric_limits<double>::max() / 2.0;
}

bool Bma::has_feasible_lower_cost(const Individual& ind) {
    return has_valid_lower_cost(ind) && ind.lower_cost < static_cast<double>(INFEASIBLE) - EPSILON;
}

bool Bma::lower_aware_less(const std::unique_ptr<Individual>& lhs,
                           const std::unique_ptr<Individual>& rhs) {
    const bool lhs_checked = has_valid_lower_cost(*lhs);
    const bool rhs_checked = has_valid_lower_cost(*rhs);
    const int lhs_rank = !lhs_checked ? 1 : (lhs->lower_cost >= static_cast<double>(INFEASIBLE) - EPSILON ? 2 : 0);
    const int rhs_rank = !rhs_checked ? 1 : (rhs->lower_cost >= static_cast<double>(INFEASIBLE) - EPSILON ? 2 : 0);

    if (lhs_rank != rhs_rank) {
        return lhs_rank < rhs_rank;
    }

    if (lhs_rank == 0 && std::abs(lhs->lower_cost - rhs->lower_cost) > EPSILON) {
        return lhs->lower_cost < rhs->lower_cost;
    }

    if (std::abs(lhs->upper_cost - rhs->upper_cost) > EPSILON) {
        return lhs->upper_cost < rhs->upper_cost;
    }

    return lhs->num_routes < rhs->num_routes;
}

void Bma::breed_next_population() {
    if (population.empty()) return;

    const int target_size = static_cast<int>(population.size());
    const int survivor_limit = std::min(
        target_size,
        std::max(1, static_cast<int>(std::round(elite_survival_ratio * static_cast<double>(target_size)))));
    const int elite_count = std::max(2, static_cast<int>(std::round(elite_ratio * static_cast<double>(target_size))));
    const int immigrant_count = std::max(1, static_cast<int>(std::round(immigrant_ratio * static_cast<double>(target_size))));
    const int elite_immigrant_children = static_cast<int>(
        std::round(elite_immigrant_child_ratio * static_cast<double>(std::max(0, target_size - survivor_limit))));

    elite_chromosomes_buffer.clear();
    elite_parent_upper_buffer.clear();
    immigrant_chromosomes_buffer.clear();
    survivor_chromosomes_buffer.clear();
    elite_chromosomes_buffer.reserve(elite_count + 1);
    elite_parent_upper_buffer.reserve(elite_count + 1);
    immigrant_chromosomes_buffer.reserve(immigrant_count);
    survivor_chromosomes_buffer.reserve(survivor_limit);
    offspring_parent_best_upper_buffer.assign(target_size, std::numeric_limits<double>::max());
    offspring_needs_light_eval_buffer.assign(target_size, 0);

    const auto append_unique_chromosome = [&](std::vector<int> chromosome, const double parent_upper) {
        if (chromosome.size() != static_cast<size_t>(instance->num_customer_)) {
            return;
        }
        for (size_t i = 0; i < elite_chromosomes_buffer.size(); ++i) {
            if (elite_chromosomes_buffer[i] == chromosome) {
                elite_parent_upper_buffer[i] = std::min(elite_parent_upper_buffer[i], parent_upper);
                return;
            }
        }
        elite_chromosomes_buffer.push_back(std::move(chromosome));
        elite_parent_upper_buffer.push_back(parent_upper);
    };

    if (has_feasible_lower_cost(*global_best_lower)) {
        append_unique_chromosome(global_best_lower->get_chromosome(), global_best_lower->upper_cost);
    }

    for (const auto& ind : population) {
        if (static_cast<int>(elite_chromosomes_buffer.size()) >= elite_count) {
            break;
        }
        if (has_feasible_lower_cost(*ind)) {
            append_unique_chromosome(ind->get_chromosome(), ind->upper_cost);
        }
    }

    for (const auto& ind : population) {
        if (static_cast<int>(elite_chromosomes_buffer.size()) >= elite_count) {
            break;
        }
        append_unique_chromosome(ind->get_chromosome(), ind->upper_cost);
    }

    for (int i = 0; i < immigrant_count; ++i) {
        immigrant_chromosomes_buffer.push_back(random_chromosome());
    }

    const auto append_unique_survivor = [&](const Individual& ind) {
        if (static_cast<int>(survivor_chromosomes_buffer.size()) >= survivor_limit) {
            return;
        }
        std::vector<int> chromosome = ind.get_chromosome();
        if (chromosome.size() != static_cast<size_t>(instance->num_customer_)) {
            return;
        }
        const bool is_duplicate = std::any_of(
            survivor_chromosomes_buffer.begin(), survivor_chromosomes_buffer.end(),
            [&](const std::vector<int>& existing) { return existing == chromosome; });
        if (is_duplicate) {
            return;
        }
        const int slot = static_cast<int>(survivor_chromosomes_buffer.size());
        survivor_chromosomes_buffer.push_back(std::move(chromosome));
        *survivor_buffer[slot] = ind;
    };

    if (has_feasible_lower_cost(*global_best_lower)) {
        append_unique_survivor(*global_best_lower);
    }

    for (const auto& ind : population) {
        if (static_cast<int>(survivor_chromosomes_buffer.size()) >= survivor_limit) {
            break;
        }
        if (has_feasible_lower_cost(*ind)) {
            append_unique_survivor(*ind);
        }
    }

    for (const auto& ind : population) {
        if (static_cast<int>(survivor_chromosomes_buffer.size()) >= survivor_limit) {
            break;
        }
        append_unique_survivor(*ind);
    }

    int write_idx = 0;
    for (; write_idx < static_cast<int>(survivor_chromosomes_buffer.size()); ++write_idx) {
        *population[write_idx] = *survivor_buffer[write_idx];
    }
    const int actual_survivor_count = write_idx;

    std::uniform_int_distribution<int> elite_pick(0, static_cast<int>(elite_chromosomes_buffer.size()) - 1);
    std::uniform_int_distribution<int> immigrant_pick(0, static_cast<int>(immigrant_chromosomes_buffer.size()) - 1);

    while (write_idx < target_size && within_global_budget()) {
        const int parent_a_idx = elite_pick(random_engine);
        const std::vector<int>& parent_a = elite_chromosomes_buffer[parent_a_idx];
        const double parent_a_upper = elite_parent_upper_buffer[parent_a_idx];

        const bool use_immigrant_parent =
            ((write_idx - actual_survivor_count < elite_immigrant_children) ||
             elite_chromosomes_buffer.size() < 2) &&
            !immigrant_chromosomes_buffer.empty();

        const std::vector<int>* parent_b = nullptr;
        double parent_b_upper = std::numeric_limits<double>::max();
        if (use_immigrant_parent) {
            parent_b = &immigrant_chromosomes_buffer[immigrant_pick(random_engine)];
        } else {
            int parent_b_idx = parent_a_idx;
            while (parent_b_idx == parent_a_idx) {
                parent_b_idx = elite_pick(random_engine);
            }
            parent_b = &elite_chromosomes_buffer[parent_b_idx];
            parent_b_upper = elite_parent_upper_buffer[parent_b_idx];
        }

        order_crossover(parent_a, *parent_b, crossover_child_buffer);
        if (uniform_real_dist(random_engine) < mutation_rate) {
            mutate_chromosome(crossover_child_buffer);
        }

        decode_chromosome_into_individual(crossover_child_buffer, population[write_idx].get());
        offspring_parent_best_upper_buffer[write_idx] = std::min(parent_a_upper, parent_b_upper);
        offspring_needs_light_eval_buffer[write_idx] = 1;
        ++write_idx;
    }

    if (write_idx < target_size) {
        population.resize(write_idx);
        offspring_parent_best_upper_buffer.resize(write_idx, std::numeric_limits<double>::max());
        offspring_needs_light_eval_buffer.resize(write_idx, 0);
    }
}

void Bma::update_global_upper(const Individual& ind) const {
    if (ind.upper_cost < global_best_upper->upper_cost - EPSILON) {
        *global_best_upper = ind;
    }
}

void Bma::update_global_lower(const Individual& ind) const {
    if (ind.lower_cost < global_best_lower->lower_cost - EPSILON) {
        *global_best_lower = ind;
    }
}

void Bma::ensure_global_lower_available() const {
    if (global_best_lower->lower_cost < std::numeric_limits<double>::max() / 2.0) {
        return;
    }

    if (population.empty()) {
        *global_best_lower = *global_best_upper;
    } else {
        *global_best_lower = *population.front();
        if (global_best_upper->upper_cost < global_best_lower->upper_cost - EPSILON) {
            *global_best_lower = *global_best_upper;
        }
    }

    follower->run(global_best_lower.get());
}

std::vector<int> Bma::random_chromosome() {
    std::vector<int> chromosome = preprocessor->customer_ids_;
    std::shuffle(chromosome.begin(), chromosome.end(), random_engine);
    return chromosome;
}

void Bma::order_crossover(const std::vector<int>& parent_a, const std::vector<int>& parent_b, std::vector<int>& child) {
    const int n = static_cast<int>(parent_a.size());
    if (n <= 1 || parent_b.size() != parent_a.size()) {
        child = parent_a;
        return;
    }

    child.assign(n, -1);
    if (static_cast<int>(crossover_used_buffer.size()) < instance->problem_size_) {
        crossover_used_buffer.resize(instance->problem_size_, 0);
    }
    std::fill(crossover_used_buffer.begin(), crossover_used_buffer.end(), 0);

    std::uniform_int_distribution<int> cut_dist(0, n - 1);
    int left = cut_dist(random_engine);
    int right = cut_dist(random_engine);
    if (left > right) std::swap(left, right);

    for (int i = left; i <= right; ++i) {
        child[i] = parent_a[i];
        crossover_used_buffer[parent_a[i]] = 1;
    }

    int child_pos = (right + 1) % n;
    for (int offset = 0; offset < n; ++offset) {
        const int gene = parent_b[(right + 1 + offset) % n];
        if (crossover_used_buffer[gene]) continue;
        child[child_pos] = gene;
        crossover_used_buffer[gene] = 1;
        child_pos = (child_pos + 1) % n;
    }
}

void Bma::mutate_chromosome(std::vector<int>& chromosome) {
    if (chromosome.size() <= 1) return;

    std::uniform_int_distribution<int> pos_dist(0, static_cast<int>(chromosome.size()) - 1);
    int i = pos_dist(random_engine);
    int j = pos_dist(random_engine);
    while (j == i) {
        j = pos_dist(random_engine);
    }
    if (i > j) std::swap(i, j);

    std::uniform_int_distribution<int> move_dist(0, 2);
    switch (move_dist(random_engine)) {
        case 0:
            std::swap(chromosome[i], chromosome[j]);
            break;
        case 1: {
            const int gene = chromosome[j];
            for (int k = j; k > i; --k) {
                chromosome[k] = chromosome[k - 1];
            }
            chromosome[i] = gene;
            break;
        }
        case 2:
            std::reverse(chromosome.begin() + i, chromosome.begin() + j + 1);
            break;
        default:
            break;
    }
}

void Bma::decode_chromosome_into_individual(const std::vector<int>& chromosome, Individual* ind) {
    decoded_routes_buffer.clear();
    initializer->prins_split(chromosome, decoded_routes_buffer);
    decoded_demands_buffer.clear();
    decoded_demands_buffer.reserve(decoded_routes_buffer.size());
    for (const auto& route : decoded_routes_buffer) {
        int demand = 0;
        for (int pos = 1; pos + 1 < static_cast<int>(route.size()); ++pos) {
            demand += instance->get_customer_demand_(route[pos]);
        }
        decoded_demands_buffer.push_back(demand);
    }
    ind->clean();
    ind->load_routes(decoded_routes_buffer,
                     instance->compute_total_distance(decoded_routes_buffer),
                     decoded_demands_buffer);
}

void Bma::open_log_for_evolution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const std::string file_name = "evols." + instance->instance_name_ + ".csv";
    log_evolution.open(directory / file_name);
    log_evolution << "generation,iter_global,best_upper,best_lower,pop_best_upper,pop_best_lower,"
                  << "unique_chromosomes,unique_chromosome_ratio,"
                  << "light_offspring_count,light_offspring_improved,light_offspring_improved_ratio,"
                  << "topk_run_refine_gap_avg,topk_run_refine_gap_max,topk_run_refine_rel_gap_avg,"
                  << "follower_triggers,local_search_calls,evals,time\n";
}

void Bma::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.clear();
    log_evolution.close();
}

void Bma::flush_row_into_evol_log() {
    oss_row_evol << generation << "," << iter_global << ",";

    const auto write_cost = [&](const double value) {
        if (value > 1e6) {
            oss_row_evol << std::scientific << std::setprecision(3) << value;
        } else {
            oss_row_evol << std::fixed << std::setprecision(3) << value;
        }
        oss_row_evol << std::defaultfloat;
    };

    write_cost(global_best_upper->upper_cost);
    oss_row_evol << ",";
    write_cost(global_best_lower->lower_cost);
    oss_row_evol << ",";
    write_cost(last_population_best_upper);
    oss_row_evol << ",";
    write_cost(last_population_best_lower);
    oss_row_evol << ","
                 << last_unique_chromosome_count << ","
                 << std::fixed << std::setprecision(4) << last_unique_chromosome_ratio << ","
                 << last_light_offspring_count << ","
                 << last_light_offspring_improved_count << ","
                 << std::fixed << std::setprecision(4) << last_light_offspring_improved_ratio << ",";

    const auto write_metric = [&](const double value, const int precision = 6) {
        if (value < 0.0) {
            oss_row_evol << "NA";
        } else {
            oss_row_evol << std::fixed << std::setprecision(precision) << value;
        }
    };

    write_metric(last_topk_run_refine_gap_avg, 3);
    oss_row_evol << ",";
    write_metric(last_topk_run_refine_gap_max, 3);
    oss_row_evol << ",";
    write_metric(last_topk_run_refine_rel_gap_avg, 6);
    oss_row_evol << ","
                 << follower_triggers << ","
                 << local_search_calls << ","
                 << std::fixed << std::setprecision(2) << instance->get_evals() << ","
                 << duration.count()
                 << "\n";
}

void Bma::save_log_for_solution() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const std::string file_name = "solution." + instance->instance_name_ + ".txt";
    log_solution.open(directory / file_name);
    log_solution << std::fixed << std::setprecision(5) << global_best_lower->lower_cost << "\n";
    for (int i = 0; i < follower->num_routes; ++i) {
        for (int j = 0; j < follower->lower_num_nodes_per_route[i]; ++j) {
            log_solution << follower->lower_routes[i][j] << ",";
        }
        log_solution << "\n";
    }
    log_solution.close();
}

void Bma::save_log_for_profile() const {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / std::to_string(seed);

    create_directories_if_not_exists(directory);

    const std::string file_name = "profile." + instance->instance_name_ + ".txt";
    std::ofstream log_profile(directory / file_name);
    log_profile << "population_size=" << population_size << "\n"
                << "elite_ratio=" << elite_ratio << "\n"
                << "elite_survival_ratio=" << elite_survival_ratio << "\n"
                << "immigrant_ratio=" << immigrant_ratio << "\n"
                << "elite_immigrant_child_ratio=" << elite_immigrant_child_ratio << "\n"
                << "mutation_rate=" << mutation_rate << "\n"
                << "deep_intensify_ratio=" << deep_intensify_ratio << "\n"
                << "light_phase=leader_light_descent\n"
                << "local_search_coverage_factor=" << local_search_coverage_factor << "\n"
                << "local_search_idle_min=" << local_search_idle_min << "\n"
                << "local_search_idle_max=" << local_search_idle_max << "\n"
                << "low_opt_trigger_margin=" << low_opt_trigger_margin << "\n"
                << "follower_triggers=" << follower_triggers << "\n"
                << "local_search_calls=" << local_search_calls << "\n"
                << "diagnostic_topk=" << kDiagnosticTopK << "\n"
                << "avg_unique_chromosome_ratio="
                << (diagnostic_generation_count > 0
                    ? diagnostic_unique_chromosome_ratio_sum / static_cast<double>(diagnostic_generation_count)
                    : 0.0) << "\n"
                << "avg_light_offspring_improved_ratio="
                << (diagnostic_generation_count > 0
                    ? diagnostic_light_offspring_improved_ratio_sum / static_cast<double>(diagnostic_generation_count)
                    : 0.0) << "\n"
                << "avg_topk_run_refine_rel_gap="
                << (diagnostic_topk_run_refine_sample_count > 0
                    ? diagnostic_topk_run_refine_rel_gap_sum / static_cast<double>(diagnostic_topk_run_refine_sample_count)
                    : 0.0) << "\n"
                << "last_unique_chromosome_count=" << last_unique_chromosome_count << "\n"
                << "last_unique_chromosome_ratio=" << last_unique_chromosome_ratio << "\n"
                << "last_light_offspring_count=" << last_light_offspring_count << "\n"
                << "last_light_offspring_improved_count=" << last_light_offspring_improved_count << "\n"
                << "last_light_offspring_improved_ratio=" << last_light_offspring_improved_ratio << "\n"
                << "last_topk_run_refine_gap_avg=" << last_topk_run_refine_gap_avg << "\n"
                << "last_topk_run_refine_gap_max=" << last_topk_run_refine_gap_max << "\n"
                << "last_topk_run_refine_rel_gap_avg=" << last_topk_run_refine_rel_gap_avg << "\n"
                << "final_best_upper=" << global_best_upper->upper_cost << "\n"
                << "final_best_lower=" << global_best_lower->lower_cost << "\n";
}
