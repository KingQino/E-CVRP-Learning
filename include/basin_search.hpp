//
// Created by Yinghao Qin on 15/04/2026.
//

#ifndef BASIN_SEARCH_HPP
#define BASIN_SEARCH_HPP

#include "case.hpp"
#include "initializer.hpp"
#include "leader_single.hpp"
#include "follower.hpp"
#include "individual.hpp"
#include "heuristic_interface.hpp"
#include "stats_interface.hpp"

#include <array>
#include <memory>

class BasinSearch final : public HeuristicInterface, public StatsInterface {
public:
    enum class CandidateGenerator { Alns, Constructive, ElitePathRelinking };

    // Runtime configuration and high-level search state.
    bool enable_logging;
    int stop_criteria;

    long iter_global;            // Unified iteration counter across ALNS and LAHC.
    long cycle_idx;              // Restart-cycle counter; bootstrap runs before the first increment.
    long guided_restart_count;   // Kept for legacy profiling; guided restarts are disabled in the current framework.
    long random_restart_count;   // Restart cycles seeded from a freshly constructed solution.

    long alns_iter;              // Iterations completed in the current ALNS stage.
    long alns_idle_iter;         // Consecutive ALNS iterations without a new stage best.
    long alns_total_iters;       // Total ALNS iterations across all restart cycles.
    long lahc_iter;              // Iterations completed in the current LAHC stage.
    long lahc_idle_iter;         // Consecutive LAHC iterations without a strict upper-cost improvement.
    long lahc_total_iters;       // Total LAHC iterations across all restart cycles.

    long history_length;         // LAHC acceptance-history window size.
    double num_successful_moves_per_history; // Successful LAHC moves counted in the current history window.
    double ratio_successful_moves;           // Success ratio measured over the most recent LAHC history window.
    double low_opt_trigger_margin;           // Upper-cost threshold that triggers follower evaluation in LAHC.
    std::vector<double> history_list; // LAHC acceptance history window.

    std::unique_ptr<Individual> current;           // Incumbent manipulated by the active stage.
    std::unique_ptr<Individual> alns_candidate;    // Scratch solution rebuilt inside ALNS.
    std::unique_ptr<Individual> global_best_upper; // Best upper-level routing structure seen so far.
    std::unique_ptr<Individual> global_best_lower; // Best follower-evaluated solution seen so far.

    Initializer* initializer;
    LeaderSingle* leader;
    Follower* follower;

    BasinSearch(int seed, Case* instance, Preprocessor* preprocessor,
                CandidateGenerator candidate_generator = CandidateGenerator::Alns);
    ~BasinSearch() override;

    double run() override;
    void initialize_heuristic() override;
    void run_bootstrap_cycle();
    void restart_heuristic();
    void run_heuristic() override;

    void open_log_for_evolution() override;
    void close_log_for_evolution() override;
    void flush_row_into_evol_log() override;
    void save_log_for_solution() override;
    void save_log_for_profile() const;

private:
    // Reusable scratch buffers for hot ALNS operator paths.
    struct ScratchBuffers {
        std::vector<int> customer_pool;
        std::vector<int> selected_customers;
        std::vector<int> rebuilt_demands;
        std::vector<std::vector<int>> rebuilt_routes;
        std::vector<char> node_marks;
    };


    // Lightweight route containers used during ruin-and-recreate.
    struct WorkingSolution {
        std::vector<std::vector<int>> routes;
        std::vector<int> route_demands;
        std::vector<int> removed_customers;
        double total_cost;
    };

    // Candidate pools used to bridge ALNS exploration and basin intensification.
    struct BasinCandidate {
        std::unique_ptr<Individual> solution;
        std::vector<uint64_t> signature;
        bool follower_checked;
        long discovery_iter;
        double max_similarity_to_archive;

        BasinCandidate(Case* instance, Preprocessor* preprocessor);
        BasinCandidate(BasinCandidate&&) noexcept = default;
        BasinCandidate& operator=(BasinCandidate&&) noexcept = default;
        BasinCandidate(const BasinCandidate&) = delete;
        BasinCandidate& operator=(const BasinCandidate&) = delete;
    };

    struct ExploredBasinRep {
        std::unique_ptr<Individual> solution;
        std::vector<uint64_t> signature;
        bool follower_checked;
        long completion_cycle;

        ExploredBasinRep(Case* instance, Preprocessor* preprocessor);
        ExploredBasinRep(ExploredBasinRep&&) noexcept = default;
        ExploredBasinRep& operator=(ExploredBasinRep&&) noexcept = default;
        ExploredBasinRep(const ExploredBasinRep&) = delete;
        ExploredBasinRep& operator=(const ExploredBasinRep&) = delete;
    };

    struct EliteArchiveEntry {
        std::unique_ptr<Individual> solution;
        std::vector<uint64_t> signature;
        bool follower_checked;
        long insertion_iter;

        EliteArchiveEntry(Case* instance, Preprocessor* preprocessor);
        EliteArchiveEntry(EliteArchiveEntry&&) noexcept = default;
        EliteArchiveEntry& operator=(EliteArchiveEntry&&) noexcept = default;
        EliteArchiveEntry(const EliteArchiveEntry&) = delete;
        EliteArchiveEntry& operator=(const EliteArchiveEntry&) = delete;
    };

    // Search operator catalogs and archive sizing.
    enum class DestroyMethod : int { Random = 0, Geo = 1 };
    enum class RepairMethod : int { Regret2 = 0, Regret2Randomized = 1 };
    enum class ConstructiveMethod : int {
        Split = 0,
        GreedyRandom = 1,
        GreedyDeterministic = 2,
        Hien = 3,
        RandomNearest = 4,
        RandomSweep = 5
    };

    static constexpr int kNumDestroyMethods = 2;
    static constexpr int kNumRepairMethods = 2;
    static constexpr int kNumConstructiveMethods = 6;
    static constexpr double kPoolDuplicateSimilarityThreshold = 0.90;
    static constexpr int kExploredBasinArchiveSize = 5;
    static constexpr int kEliteArchiveSize = 8;

    static inline constexpr std::array<const char*, kNumDestroyMethods> kDestroyLabels = {
        "random_destroy",
        "geo_destroy"
    };
    static inline constexpr std::array<const char*, kNumRepairMethods> kRepairLabels = {
        "regret2",
        "regret2_randomized"
    };
    static inline constexpr std::array<const char*, kNumConstructiveMethods> kConstructiveLabels = {
        "split",
        "greedy_random",
        "greedy_deterministic",
        "hien_cluster",
        "random_nearest",
        "random_sweep"
    };

    // Tunable BasinSearch parameters.
    CandidateGenerator candidate_generator;
    double start_deviation;          // Initial acceptance slack used by the ALNS acceptance test.
    double adaptive_decay;           // Exponential smoothing factor for destroy/repair operator weights.
    double adaptive_score_accepted;  // Reward assigned when an ALNS candidate is accepted.
    double adaptive_score_improved;  // Reward assigned when an accepted ALNS candidate improves the incumbent.
    double adaptive_score_global_best; // Reward assigned when ALNS finds a new global upper best.
    double min_destroy_ratio;        // Lower destroy-size bound as a fraction of customers.
    double max_destroy_ratio;        // Upper destroy-size bound as a fraction of customers.
    int min_destroy_abs;             // Lower destroy-size bound in absolute customer count.
    int max_destroy_abs;             // Upper destroy-size bound in absolute customer count.
    double geo_destroy_rand_factor;  // Bias controlling how strongly geo destroy prefers close neighbors.
    double repair_rand_factor;       // Randomization strength used by the randomized regret-2 repair.

    int alns_idle_limit;         // ALNS idle iterations allowed before switching to LAHC.
    int promising_candidate_count;
    double diversity_similarity_threshold;

    // Adaptive search state.
    std::uniform_real_distribution<> history_noise;
    std::array<double, kNumDestroyMethods> destroy_weights{};
    std::array<double, kNumRepairMethods> repair_weights{};
    std::array<long, kNumDestroyMethods> destroy_calls{};
    std::array<long, kNumRepairMethods> repair_calls{};
    std::array<long, kNumDestroyMethods> destroy_successes{};
    std::array<long, kNumRepairMethods> repair_successes{};
    std::array<double, kNumDestroyMethods> destroy_time_sec{};
    std::array<double, kNumRepairMethods> repair_time_sec{};

    std::vector<BasinCandidate> promising_candidates;   // ALNS basins waiting for LAHC intensification.
    std::vector<ExploredBasinRep> explored_basin_archive; // Recently explored basins kept for diversity checks.
    std::vector<EliteArchiveEntry> elite_archive; // Quality/diverse basin representatives used by path relinking.
    ScratchBuffers scratch_buffers;

    // Per-cycle snapshots used by summaries and traces.
    double stage_best_upper_cost; // Best upper cost found in the current ALNS stage.
    int last_destroy_idx;
    int last_repair_idx;
    std::string last_seed_label;
    std::string last_candidate_selection_mode;
    int last_candidate_count;
    double last_selected_upper_cost;
    double last_selected_lower_cost;
    double last_basin_upper_cost;
    double last_basin_lower_cost;
    double last_archive_similarity;

    // Lightweight profiling accumulators.
    double prof_leader_greedy_sec;
    double prof_lahc_neigh_sec;
    double prof_follower_run_sec;
    double prof_follower_refine_sec;
    long prof_lahc_neigh_calls;
    long prof_follower_run_calls;

    std::ofstream log_alns_trace;
    std::ofstream log_lahc_trace;
    std::ofstream log_events;
    std::ofstream log_best_lower_trace;

    // Lifecycle and restart management.
    void reset_adaptive_state();
    void refresh_duration();
    [[nodiscard]] bool within_global_budget();
    [[nodiscard]] bool has_valid_lower_incumbent() const;
    void ensure_lower_incumbent_for_output() const;
    void run_follower_and_update(Individual* ind);
    void update_global_bests(const Individual& ind, bool follower_checked) const;
    void construct_random_seed(Individual* seed_solution) const;
    void prepare_random_seed(Individual* seed_solution) const;
    void run_profiled_greedy_descent(Individual* ind);
    void construct_seed_by_method(Individual* seed_solution, ConstructiveMethod method);

    // Working-solution conversion and ALNS operators.
    static void export_working_solution(const Individual* ind, WorkingSolution& work);
    void load_working_solution(Individual* ind, const WorkingSolution& work) const;
    int calc_destroy_count();
    void remove_customers_from_routes(WorkingSolution& work, const std::vector<int>& selected_customers);
    void destroy_random(WorkingSolution& work);
    void destroy_geo(WorkingSolution& work);
    void apply_destroy(WorkingSolution& work, DestroyMethod method);
    [[nodiscard]] bool find_best_insertion(const std::vector<int>& route, int customer, int& best_pos, double& best_delta) const;
    [[nodiscard]] double route_cost_for_new_customer(int customer) const;
    void insert_customer(WorkingSolution& work, int route_idx, int customer, int insert_pos, double route_delta) const;
    bool repair_regret2(WorkingSolution& work, double randomized_factor);
    bool apply_repair(WorkingSolution& work, RepairMethod method);
    [[nodiscard]] int roulette_wheel_selection(const double* weights, int count);
    [[nodiscard]] double calc_score(bool accepted, bool improved, bool new_best_upper) const;
    [[nodiscard]] double acceptance_deviation() const;
    [[nodiscard]] bool should_accept(double candidate_upper) const;

    // Basin archive and similarity bookkeeping.
    static bool solution_is_better(const Individual& lhs, bool lhs_checked, const Individual& rhs, bool rhs_checked);
    static bool candidate_is_better(const BasinCandidate& lhs, const BasinCandidate& rhs);
    static bool elite_entry_is_better(const EliteArchiveEntry& lhs, const EliteArchiveEntry& rhs);
    void consider_promising_candidate(const Individual& ind, bool follower_checked);
    void update_explored_basin_archive(const Individual& ind, bool follower_checked);
    void consider_elite_solution(const Individual& ind, bool follower_checked);
    void warmup_elite_archive(int attempts);
    [[nodiscard]] EliteArchiveEntry* select_elite_target(const Individual& source, double& similarity_to_source);
    [[nodiscard]] bool path_relink_between(const Individual& source, const Individual& target, Individual* out_candidate);
    [[nodiscard]] BasinCandidate* select_basin_candidate();
    [[nodiscard]] std::vector<uint64_t> build_upper_edge_signature(const Individual& ind) const;
    [[nodiscard]] static double calc_signature_similarity(const std::vector<uint64_t>& lhs_sig, const std::vector<uint64_t>& rhs_sig);
    [[nodiscard]] double calc_edge_similarity(const Individual& lhs, const Individual& rhs) const;

    // Stage runners.
    void run_alns_stage(const Individual& seed_solution);
    void run_constructive_stage(const Individual& seed_solution);
    void run_elite_path_relinking_stage(const Individual& seed_solution);
    void run_lahc_stage(const Individual& seed_solution);

    // Logging and profiling output.
    static void write_csv_cost(std::ostream& os, double value);
    void log_event(const char* phase, long phase_iter, const char* event, double upper_cost, double lower_cost, double value1, double value2, const std::string& detail);
    void log_alns_iteration(long removed_count, bool candidate_built, double candidate_upper_before_ls, double candidate_upper_after_ls, bool accepted, bool improved, bool new_best_upper);
    void log_lahc_window(long window_id, long window_size, long window_moves, long window_follower_runs);
    void log_best_lower_update();
    void log_cycle_candidate_selected();
    void log_cycle_end();
};

#endif // BASIN_SEARCH_HPP
