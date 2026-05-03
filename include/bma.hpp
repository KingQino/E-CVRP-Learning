//
// Created by Codex on 28/04/2026.
//

#ifndef BMA_HPP
#define BMA_HPP

#include "case.hpp"
#include "follower.hpp"
#include "heuristic_interface.hpp"
#include "individual.hpp"
#include "initializer.hpp"
#include "leader_memetic.hpp"
#include "stats_interface.hpp"

#include <memory>

class Bma final : public HeuristicInterface, public StatsInterface {
public:
    bool enable_logging;
    int stop_criteria;

    long generation;
    long iter_global;
    long follower_triggers;
    long local_search_calls;

    double low_opt_trigger_margin;
    int population_size;
    double elite_ratio;
    double elite_survival_ratio;
    double immigrant_ratio;
    double elite_immigrant_child_ratio;
    double mutation_rate;
    double local_search_coverage_factor;
    double deep_intensify_ratio;
    int local_search_idle_min;
    int local_search_idle_max;

    std::unique_ptr<Individual> global_best_upper;
    std::unique_ptr<Individual> global_best_lower;

    Initializer* initializer;
    LeaderMemetic* leader;
    Follower* follower;

    std::vector<std::unique_ptr<Individual>> population;

    Bma(int seed, Case* instance, Preprocessor* preprocessor);
    ~Bma() override;

    double run() override;
    void initialize_heuristic() override;
    void run_heuristic() override;

    void open_log_for_evolution() override;
    void close_log_for_evolution() override;
    void flush_row_into_evol_log() override;
    void save_log_for_solution() override;
    void save_log_for_profile() const;

private:
    double last_population_best_upper;
    double last_population_best_lower;
    int last_unique_chromosome_count;
    double last_unique_chromosome_ratio;
    int last_light_offspring_count;
    int last_light_offspring_improved_count;
    double last_light_offspring_improved_ratio;
    double last_topk_run_refine_gap_avg;
    double last_topk_run_refine_gap_max;
    double last_topk_run_refine_rel_gap_avg;
    long diagnostic_generation_count;
    double diagnostic_unique_chromosome_ratio_sum;
    double diagnostic_light_offspring_improved_ratio_sum;
    double diagnostic_topk_run_refine_rel_gap_sum;
    long diagnostic_topk_run_refine_sample_count;
    std::vector<std::vector<int>> elite_chromosomes_buffer;
    std::vector<double> elite_parent_upper_buffer;
    std::vector<std::vector<int>> immigrant_chromosomes_buffer;
    std::vector<std::vector<int>> survivor_chromosomes_buffer;
    std::vector<std::unique_ptr<Individual>> survivor_buffer;
    std::vector<double> offspring_parent_best_upper_buffer;
    std::vector<char> offspring_needs_light_eval_buffer;
    std::vector<int> crossover_child_buffer;
    std::vector<char> crossover_used_buffer;
    std::vector<std::vector<int>> decoded_routes_buffer;
    std::vector<int> decoded_demands_buffer;
    std::unique_ptr<Individual> diagnostic_individual_buffer;

    [[nodiscard]] bool within_global_budget();
    void refresh_duration();
    void reset_generation_diagnostics();
    void finalize_generation_diagnostics();
    [[nodiscard]] int count_unique_chromosomes() const;
    void evaluate_topk_run_refine_gap();

    void seed_initial_population();
    void intensify_population();
    void sort_population_by_upper();
    void sort_population_lower_aware();
    void intensify_individual(Individual* ind);
    void search_individual(Individual* ind, int move_budget, int stagnation_limit);
    void breed_next_population();

    [[nodiscard]] static bool has_valid_lower_cost(const Individual& ind);
    [[nodiscard]] static bool has_feasible_lower_cost(const Individual& ind);
    [[nodiscard]] static bool lower_aware_less(const std::unique_ptr<Individual>& lhs,
                                               const std::unique_ptr<Individual>& rhs);
    void update_global_upper(const Individual& ind) const;
    void update_global_lower(const Individual& ind) const;
    void ensure_global_lower_available() const;

    [[nodiscard]] std::vector<int> random_chromosome();
    void order_crossover(const std::vector<int>& parent_a, const std::vector<int>& parent_b, std::vector<int>& child);
    void mutate_chromosome(std::vector<int>& chromosome);
    void decode_chromosome_into_individual(const std::vector<int>& chromosome, Individual* ind);
};

#endif // BMA_HPP
