//
// Created by Yinghao Qin on 09/06/2025.
//

#include "lahc.hpp"

#include <algorithm>
#include <numeric>

namespace {
constexpr double kScoreW1 = 0.20;
constexpr double kScoreW2 = 0.30;
constexpr double kScoreW3 = 0.25;
constexpr double kScoreW4 = 0.25;
constexpr double kScoreIdleCap = 20.0;
constexpr double kScoreDriftCap = 0.01;
constexpr long kLightCooldownWindows = 2L;
constexpr long kModerateCooldownWindows = 2L;
constexpr int kEliteRestartPeriod = 3;
constexpr double kEliteRestartUpperGuardRatio = 1.01;
constexpr double kStrongRatioThreshold = 0.01;
constexpr double kStrongDriftThreshold = 1e-3;
constexpr long kLightUpperIdleThreshold = 5L;
constexpr double kLightRatioThreshold = 0.30;
constexpr double kLightStdRatioThreshold = 0.50;
constexpr double kLightDriftThreshold = 5e-4;
constexpr double kLightHistoryResetFraction = 0.15;
constexpr long kModerateUpperIdleThreshold = 5L;
constexpr long kModerateFullIdleThreshold = 2L;
constexpr double kModerateRatioThreshold = 0.10;
constexpr double kModerateStdRatioThreshold = 0.25;
constexpr double kModerateDriftThreshold = 1e-3;
constexpr double kModerateHistoryResetFraction = 0.45;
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
    perturb_history_noise = uniform_real_distribution<>(1.0, 1.05);
    restart_idx = 0;
    is_global_best_improved_from_last_cycle = false;
    is_upper_best_improved_from_last_cycle = false;
    restart_best_upper_cost = std::numeric_limits<double>::max();
    light_cooldown_windows_remaining = 0L;
    moderate_cooldown_windows_remaining = 0L;
    prof_leader_greedy_sec = 0.0;
    prof_leader_neigh_sec = 0.0;
    prof_follower_run_sec = 0.0;
    prof_follower_refine_sec = 0.0;
    prof_leader_neigh_calls = 0L;
    prof_follower_run_calls = 0L;
    light_trigger_count = 0L;
    light_total_changed_routes = 0L;
    light_total_target_changed_routes = 0L;
    light_total_attempts = 0L;
    light_total_upper_jump = 0.0;
    light_total_repair_gain = 0.0;
    light_total_refresh_fraction = 0.0;
    moderate_trigger_count = 0L;
    moderate_total_changed_routes = 0L;
    moderate_total_target_changed_routes = 0L;
    moderate_total_attempts = 0L;
    moderate_total_upper_jump = 0.0;
    moderate_total_repair_gain = 0.0;
    moderate_total_refresh_fraction = 0.0;

    initializer = new Initializer(random_engine, instance, preprocessor);
    leader = new LeaderMigrating(random_engine, instance, preprocessor);
    follower = new Follower(instance, preprocessor);

    // switch (preprocessor->params.neigh) {
    //     case 0:
    //         leader = new LeaderSingle(random_engine, instance, preprocessor);
    //         break;
    //     case 1:
    //         leader = new LeaderSequential(random_engine, instance, preprocessor);
    //         break;
    //     case 2:
    //         leader = new LeaderMigrating(random_engine, instance, preprocessor);
    //         break;
    //     default:
    //         std::cerr << "[WARN] Invalid -neigh value: " << preprocessor->params.neigh
    //                   << ", fallback to LeaderSingle (0)." << std::endl;
    //         leader = new LeaderSingle(random_engine, instance, preprocessor);
    //         break;
    // }
}

Lahc::~Lahc() {
    delete initializer;
    delete leader;
    delete follower;
    delete current;
}

void Lahc::restart_heuristic() {
    if (should_use_elite_restart()) {
        elite_restart_heuristic();
    } else {
        initialize_heuristic();
    }
}

bool Lahc::should_use_elite_restart() const {
    return restart_idx > 0
        && (restart_idx + 1) % kEliteRestartPeriod == 0
        && global_best
        && global_best->num_routes > 0
        && global_best->lower_cost < INFEASIBLE;
}

void Lahc::initialize_heuristic() {
    delete current;
    current = nullptr;
    reset_restart_state();

    construct_random_split_solution();
    run_restart_greedy_descent();
    initialize_restart_history_list();
    run_restart_follower();
    finish_restart_initialization();
}

void Lahc::construct_random_split_solution() {
    // vector<vector<int>> routes = initializer->routes_constructor_with_hien_method();
    vector<vector<int>> routes = initializer->routes_constructor_with_split();
    current = new Individual(instance, preprocessor, routes, instance->compute_total_distance(routes),
        instance->compute_demand_sum_per_route(routes));
    routes.clear();
    routes.shrink_to_fit();
}

void Lahc::elite_restart_heuristic() {
    delete current;
    current = new Individual(*global_best);
    current->lower_cost = std::numeric_limits<double>::max();
    reset_restart_state();
    is_global_best_improved_from_last_cycle = false;

    const double pre_restart_upper = current->upper_cost;
    double post_perturb_upper = pre_restart_upper;
    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        leader->strong_perturb(current);
        post_perturb_upper = current->upper_cost;
        leader->greedy_descent(current);
        prof_leader_greedy_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    } else {
        leader->strong_perturb(current);
        post_perturb_upper = current->upper_cost;
        leader->greedy_descent(current);
    }
    const double post_repair_upper = current->upper_cost;
    const bool accept_elite_restart =
        post_repair_upper <= pre_restart_upper * kEliteRestartUpperGuardRatio + EPSILON;

    for (int i = 0; i < history_length; i++) {
        history_list[i] = current->upper_cost * perturb_history_noise(random_engine);
    }
    record_diversification_event(
        accept_elite_restart ? "elite_restart" : "elite_restart_rejected",
        pre_restart_upper,
        post_perturb_upper,
        post_repair_upper,
        leader->last_strong_changed_routes,
        leader->last_strong_target_changed_routes,
        leader->last_strong_attempt_count,
        1.0
    );

    if (!accept_elite_restart) {
        delete current;
        current = nullptr;
        construct_random_split_solution();
        run_restart_greedy_descent();
        initialize_restart_history_list();
        run_restart_follower();
        finish_restart_initialization();
        return;
    }

    run_restart_follower();
    finish_restart_initialization();
}

void Lahc::reset_restart_state() {
    ++restart_idx;
    no_full_impro_win_restart = 0L;
    no_upper_impro_win_restart = 0L;
    is_upper_best_improved_from_last_cycle = false;
    restart_best_upper_cost = std::numeric_limits<double>::max();
    light_cooldown_windows_remaining = 0L;
    moderate_cooldown_windows_remaining = 0L;
}

void Lahc::run_restart_greedy_descent() {
    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        leader->greedy_descent(current);
        prof_leader_greedy_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
    } else {
        leader->greedy_descent(current);
    }
}

void Lahc::initialize_restart_history_list() {
    for (int i = 0; i < history_length; i++) {
        history_list[i] = current->upper_cost * history_noise(random_engine);
    }
}

void Lahc::run_restart_follower() {
    if (enable_logging) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        follower->run(current);
        prof_follower_run_sec += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        ++prof_follower_run_calls;
    } else {
        follower->run(current);
    }
}

void Lahc::finish_restart_initialization() {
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

        double current_cost = current->upper_cost;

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

            const bool light_trigger_allowed = (light_cooldown_windows_remaining == 0L);
            if (!light_trigger_allowed) {
                --light_cooldown_windows_remaining;
            }
            const bool moderate_trigger_allowed = (moderate_cooldown_windows_remaining == 0L);
            if (!moderate_trigger_allowed) {
                --moderate_cooldown_windows_remaining;
            }

            // Level 1: Shrink to a local basin.
            // The routing search has not improved for several windows, the explored region is shrinking,
            // and local moves still happen often enough that light diversification can redirect the basin.
            // if (light_trigger_allowed &&
            //     no_upper_impro_win_restart >= kLightUpperIdleThreshold &&
            //     ratio_successful_moves <= kLightRatioThreshold &&
            //     std_ratio <= kLightStdRatioThreshold &&
            //     drift > kLightDriftThreshold) {
            //     const double pre_div_upper = current->upper_cost;
            //     leader->light_perturb(current);
            //     const double post_perturb_upper = current->upper_cost;
            //
            //     leader->light_repair(current);
            //     const double post_repair_upper = current->upper_cost;
            //
            //     reset_history_list_fraction(kLightHistoryResetFraction);
            //     history_cost = history_list[v];
            //     current_cost = current->upper_cost;
            //     light_cooldown_windows_remaining = kLightCooldownWindows;
            //     record_light_diversification_event(
            //         pre_div_upper,
            //         post_perturb_upper,
            //         post_repair_upper,
            //         kLightHistoryResetFraction
            //     );
            // }

            // Level 2: trapped in a narrow basin
            // The search is trapped in a narrow basin and has very limited ability to escape through normal local moves.
            // if (no_upper_impro_win_restart >= kModerateUpperIdleThreshold &&
            //     no_full_impro_win_restart >= kModerateFullIdleThreshold &&
            //     ratio_successful_moves <= kModerateRatioThreshold &&
            //     std_ratio <= kModerateStdRatioThreshold &&
            //     drift <= kModerateDriftThreshold) {
            //     const double pre_div_upper = current->upper_cost;
            //     leader->moderate_perturb(current);
            //     const double post_perturb_upper = current->upper_cost;
            //     leader->moderate_repair(current);
            //     const double post_repair_upper = current->upper_cost;
            //     reset_history_list_fraction(kModerateHistoryResetFraction);
            //     history_cost = history_list[v];
            //     current_cost = current->upper_cost;
            //     record_moderate_diversification_event(
            //         pre_div_upper,
            //         post_perturb_upper,
            //         post_repair_upper,
            //         kModerateHistoryResetFraction
            //     );
            // }

            // Level 3: Search freeze
            // The search has effectively frozen, with almost no accepted moves and negligible change in the history list.
            if (ratio_successful_moves <= kStrongRatioThreshold) {
                const double pre_restart_upper = current->upper_cost;
                record_diversification_event(
                    "strong_restart",
                    pre_restart_upper,
                    pre_restart_upper,
                    pre_restart_upper,
                    0,
                    0,
                    0,
                    0.0
                );
                if (enable_logging) {
                    flush_row_into_evol_log();
                }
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
        global_best_upper_cost = std::min(global_best_upper_cost, candidate_cost);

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

void Lahc::reset_history_list_fraction(const double fraction) {
    if (history_length <= 0L || fraction <= 0.0) return;

    const long num_to_reset = std::clamp(
        static_cast<long>(std::ceil(fraction * static_cast<double>(history_length))),
        1L,
        history_length
    );

    std::vector<long> indices(static_cast<size_t>(history_length));
    std::iota(indices.begin(), indices.end(), 0L);
    std::shuffle(indices.begin(), indices.end(), random_engine);

    for (long i = 0; i < num_to_reset; ++i) {
        history_list[indices[static_cast<size_t>(i)]] = current->upper_cost * perturb_history_noise(random_engine);
    }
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
    light_cooldown_windows_remaining = 0L;
    moderate_cooldown_windows_remaining = 0L;
    cv = 0.0;
    drift = 0.0;
    score = 0.0;
    std_ratio = 1.0;
    history_std_baseline = 0.0;
    prev_history_mean = 0.0;
    prev_history_std = 0.0;
    restart_best_upper_cost = std::numeric_limits<double>::max();
    prof_leader_greedy_sec = 0.0;
    prof_leader_neigh_sec = 0.0;
    prof_follower_run_sec = 0.0;
    prof_follower_refine_sec = 0.0;
    prof_leader_neigh_calls = 0L;
    prof_follower_run_calls = 0L;
    light_trigger_count = 0L;
    light_total_changed_routes = 0L;
    light_total_target_changed_routes = 0L;
    light_total_attempts = 0L;
    light_total_upper_jump = 0.0;
    light_total_repair_gain = 0.0;
    light_total_refresh_fraction = 0.0;
    moderate_trigger_count = 0L;
    moderate_total_changed_routes = 0L;
    moderate_total_target_changed_routes = 0L;
    moderate_total_attempts = 0L;
    moderate_total_upper_jump = 0.0;
    moderate_total_repair_gain = 0.0;
    moderate_total_refresh_fraction = 0.0;

    if (enable_logging) {
        open_log_for_evolution();
        open_log_for_events();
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
        close_log_for_evolution();
        close_log_for_events();
        save_log_for_solution();
        save_log_for_profile();
        // save_log_for_history_list();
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
}

void Lahc::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.str("");
    oss_row_evol.clear();
    log_evolution.close();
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

void Lahc::open_log_for_events() {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
    / this->name
    / instance->instance_name_
    / to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "events." + instance->instance_name_ + ".csv";
    log_events.open(directory / file_name);
    log_events << "restart,iter_global,level,no_full_impro_win_restart,no_upper_impro_win_restart,ratio_moves,std_ratio,drift,score,pre_upper,post_perturb_upper,post_repair_upper,changed_routes,target_changed_routes,attempts_used,history_refresh_fraction,refresh_center_upper,post_refresh_history_min,post_refresh_history_max,post_refresh_history_std,evals,time\n";
}

void Lahc::close_log_for_events() {
    if (!log_events.is_open()) return;

    log_events << oss_row_events.str();
    oss_row_events.str("");
    oss_row_events.clear();
    log_events.close();
}

void Lahc::flush_row_into_events_log(const char* level,
                                     const double pre_upper,
                                     const double post_perturb_upper,
                                     const double post_repair_upper,
                                     const int changed_routes,
                                     const int target_changed_routes,
                                     const int attempts_used,
                                     const double history_refresh_fraction,
                                     const double refresh_center_upper,
                                     const double post_refresh_history_min,
                                     const double post_refresh_history_max,
                                     const double post_refresh_history_std,
                                     const double event_time_sec) {
    oss_row_events << restart_idx << ","
                   << iter_global << ","
                   << level << ","
                   << no_full_impro_win_restart << ","
                   << no_upper_impro_win_restart << ","
                   << std::fixed << std::setprecision(3)
                   << ratio_successful_moves << ","
                   << std_ratio << ","
                   << drift << ","
                   << score << ","
                   << pre_upper << ","
                   << post_perturb_upper << ","
                   << post_repair_upper << ","
                   << changed_routes << ","
                   << target_changed_routes << ","
                   << attempts_used << ","
                   << history_refresh_fraction << ","
                   << refresh_center_upper << ","
                   << post_refresh_history_min << ","
                   << post_refresh_history_max << ","
                   << post_refresh_history_std << ","
                   << std::fixed << std::setprecision(2)
                   << instance->get_evals() << ","
                   << event_time_sec
                   << "\n";
}

void Lahc::record_light_diversification_event(const double pre_upper,
                                              const double post_perturb_upper,
                                              const double post_repair_upper,
                                              const double history_refresh_fraction) {
    ++light_trigger_count;
    light_total_changed_routes += leader->last_light_changed_routes;
    light_total_target_changed_routes += leader->last_light_target_changed_routes;
    light_total_attempts += leader->last_light_attempt_count;
    light_total_upper_jump += (post_perturb_upper - pre_upper);
    light_total_repair_gain += (post_perturb_upper - post_repair_upper);
    light_total_refresh_fraction += history_refresh_fraction;

    record_diversification_event(
        "light",
        pre_upper,
        post_perturb_upper,
        post_repair_upper,
        leader->last_light_changed_routes,
        leader->last_light_target_changed_routes,
        leader->last_light_attempt_count,
        history_refresh_fraction
    );
}

void Lahc::record_moderate_diversification_event(const double pre_upper,
                                                 const double post_perturb_upper,
                                                 const double post_repair_upper,
                                                 const double history_refresh_fraction) {
    ++moderate_trigger_count;
    moderate_total_changed_routes += leader->last_moderate_changed_routes;
    moderate_total_target_changed_routes += leader->last_moderate_target_changed_routes;
    moderate_total_attempts += leader->last_moderate_attempt_count;
    moderate_total_upper_jump += (post_perturb_upper - pre_upper);
    moderate_total_repair_gain += (post_perturb_upper - post_repair_upper);
    moderate_total_refresh_fraction += history_refresh_fraction;

    record_diversification_event(
        "moderate",
        pre_upper,
        post_perturb_upper,
        post_repair_upper,
        leader->last_moderate_changed_routes,
        leader->last_moderate_target_changed_routes,
        leader->last_moderate_attempt_count,
        history_refresh_fraction
    );
}

void Lahc::record_diversification_event(const char* level,
                                        const double pre_upper,
                                        const double post_perturb_upper,
                                        const double post_repair_upper,
                                        const int changed_routes,
                                        const int target_changed_routes,
                                        const int attempts_used,
                                        const double history_refresh_fraction) {
    if (!enable_logging || !log_events.is_open()) return;

    const Indicators refreshed_history_metrics = calculate_statistical_indicators(history_list);
    const double event_time_sec =
        std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - start).count();
    flush_row_into_events_log(
        level,
        pre_upper,
        post_perturb_upper,
        post_repair_upper,
        changed_routes,
        target_changed_routes,
        attempts_used,
        history_refresh_fraction,
        post_repair_upper,
        refreshed_history_metrics.min,
        refreshed_history_metrics.max,
        refreshed_history_metrics.std,
        event_time_sec
    );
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

    if (const auto* single = dynamic_cast<const LeaderSingle*>(leader)) {
        single->write_operator_profile(log_profile);
    } else if (const auto* migrating = dynamic_cast<const LeaderMigrating*>(leader)) {
        migrating->write_operator_profile(log_profile);
    } else if (const auto* sequential = dynamic_cast<const LeaderSequential*>(leader)) {
        sequential->write_operator_profile(log_profile);
    }

    const double avg_light_changed_routes = light_trigger_count > 0L
        ? static_cast<double>(light_total_changed_routes) / static_cast<double>(light_trigger_count)
        : 0.0;
    const double avg_light_target_routes = light_trigger_count > 0L
        ? static_cast<double>(light_total_target_changed_routes) / static_cast<double>(light_trigger_count)
        : 0.0;
    const double avg_light_attempts = light_trigger_count > 0L
        ? static_cast<double>(light_total_attempts) / static_cast<double>(light_trigger_count)
        : 0.0;
    const double avg_light_upper_jump = light_trigger_count > 0L
        ? light_total_upper_jump / static_cast<double>(light_trigger_count)
        : 0.0;
    const double avg_light_repair_gain = light_trigger_count > 0L
        ? light_total_repair_gain / static_cast<double>(light_trigger_count)
        : 0.0;
    const double avg_light_refresh_fraction = light_trigger_count > 0L
        ? light_total_refresh_fraction / static_cast<double>(light_trigger_count)
        : 0.0;
    const double avg_moderate_changed_routes = moderate_trigger_count > 0L
        ? static_cast<double>(moderate_total_changed_routes) / static_cast<double>(moderate_trigger_count)
        : 0.0;
    const double avg_moderate_target_routes = moderate_trigger_count > 0L
        ? static_cast<double>(moderate_total_target_changed_routes) / static_cast<double>(moderate_trigger_count)
        : 0.0;
    const double avg_moderate_attempts = moderate_trigger_count > 0L
        ? static_cast<double>(moderate_total_attempts) / static_cast<double>(moderate_trigger_count)
        : 0.0;
    const double avg_moderate_upper_jump = moderate_trigger_count > 0L
        ? moderate_total_upper_jump / static_cast<double>(moderate_trigger_count)
        : 0.0;
    const double avg_moderate_repair_gain = moderate_trigger_count > 0L
        ? moderate_total_repair_gain / static_cast<double>(moderate_trigger_count)
        : 0.0;
    const double avg_moderate_refresh_fraction = moderate_trigger_count > 0L
        ? moderate_total_refresh_fraction / static_cast<double>(moderate_trigger_count)
        : 0.0;

    auto write_summary_row = [&](const char* label, const double value) {
        log_profile << std::left << std::setw(28) << label
                    << std::right << std::setw(18)
                    << std::fixed << std::setprecision(6) << value
                    << "\n";
    };

    log_profile << "\nlahc_diversification_summary\n";
    log_profile << std::left << std::setw(28) << "metric"
                << std::right << std::setw(18) << "value"
                << "\n";
    log_profile << std::string(46, '-') << "\n";
    write_summary_row("light_trigger_count", static_cast<double>(light_trigger_count));
    write_summary_row("light_avg_changed_routes", avg_light_changed_routes);
    write_summary_row("light_avg_target_routes", avg_light_target_routes);
    write_summary_row("light_avg_attempts", avg_light_attempts);
    write_summary_row("light_avg_upper_jump", avg_light_upper_jump);
    write_summary_row("light_avg_repair_gain", avg_light_repair_gain);
    write_summary_row("light_avg_refresh_frac", avg_light_refresh_fraction);
    write_summary_row("moderate_trigger_count", static_cast<double>(moderate_trigger_count));
    write_summary_row("moderate_avg_changed_routes", avg_moderate_changed_routes);
    write_summary_row("moderate_avg_target_routes", avg_moderate_target_routes);
    write_summary_row("moderate_avg_attempts", avg_moderate_attempts);
    write_summary_row("moderate_avg_upper_jump", avg_moderate_upper_jump);
    write_summary_row("moderate_avg_repair_gain", avg_moderate_repair_gain);
    write_summary_row("moderate_avg_refresh_frac", avg_moderate_refresh_fraction);

    log_profile.close();
}

void Lahc::save_log_for_history_list() const {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
    / this->name
    / instance->instance_name_
    / to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "history_list." + instance->instance_name_ + ".txt";
    std::ofstream log_history(directory / file_name);
    const auto [min, max, avg, std, size] =
        calculate_statistical_indicators(history_list);

    log_history << std::fixed << std::setprecision(3);
    log_history << "Successful ratio moves: " << ratio_successful_moves << '\n';
    log_history << "History Length: " << size << '\n';
    log_history << "Min: " << min << '\n';
    log_history << "Max: " << max << '\n';
    log_history << "Mean: " << avg << '\n';
    log_history << "Std Dev: " << std << '\n';
    log_history << '\n';

    for (std::size_t i = 0; i < history_list.size(); ++i) {
        log_history << history_list[i];
        if ((i + 1) % 10 == 0 || i + 1 == history_list.size()) {
            log_history << '\n';
        } else {
            log_history << ' ';
        }
    }
}
