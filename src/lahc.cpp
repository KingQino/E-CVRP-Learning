//
// Created by Yinghao Qin on 09/06/2025.
//

#include "lahc.hpp"

Lahc::Lahc(const int seed, Case* instance, Preprocessor* preprocessor)
: HeuristicInterface("LAHC", seed, instance, preprocessor) {
    enable_logging = preprocessor->params.enable_logging;
    stop_criteria = preprocessor->params.stop_criteria;

    iter = 0L;
    idle_iter = 0L;
    history_length = static_cast<long>(preprocessor->params.history_length);
    num_successful_moves_per_history = 0.;
    ratio_successful_moves = 1.0;
    low_opt_trigger_margin = preprocessor->params.low_opt_trigger_margin;
    history_list = vector<double>(history_length);
    current = nullptr;
    best_upper_cost = std::numeric_limits<double>::max();
    global_best = make_unique<Individual>(instance, preprocessor);
    history_noise = uniform_real_distribution(preprocessor->params.noise_lb, preprocessor->params.noise_ub); // Noise for history list
    restart_idx = 0;

    q_alpha = preprocessor->params.q_alpha;
    q_gamma = preprocessor->params.q_gamma;
    q_epsilon = preprocessor->params.q_epsilon_start;
    q_epsilon_decay = preprocessor->params.q_epsilon_decay;
    q_epsilon_min = preprocessor->params.q_epsilon_min;

    initializer = new Initializer(random_engine, instance, preprocessor);
    leader = new LeaderLahc(random_engine, instance, preprocessor);
    follower = new Follower(instance, preprocessor);
}

Lahc::~Lahc() {
    delete initializer;
    delete leader;
    delete follower;
    delete current;
}

void Lahc::initialize_heuristic() {
    delete current;
    // vector<vector<int>> routes = initializer->routes_constructor_with_hien_method();
    vector<vector<int>> routes = initializer->routes_constructor_with_split();
    current = new Individual(instance, preprocessor, routes,instance->compute_total_distance(routes),
        instance->compute_demand_sum_per_route(routes));
    routes.clear();
    routes.shrink_to_fit();

    leader->fully_greedy_local_optimum(current);
    for (int i =0; i < history_length; i++) {
        history_list[i] = current->upper_cost * history_noise(random_engine);
    }
    follower->run(current);
    if (current->lower_cost < global_best->lower_cost) {
        *global_best = *current;
    }

    this->best_upper_cost = std::min(best_upper_cost,current->upper_cost);

    this->iter = 0L;
    this->idle_iter = 0L;
    this->ratio_successful_moves = 1.0; // the largest decimal value
    this->num_successful_moves_per_history = static_cast<double>(history_length);
    this->recent_surrogate_deltas.clear();
}

void Lahc::run_heuristic() {
    bool within_budget;

    // initialise the current state and action (we assume that the initial delta is high)
    int state = to_state_index(Progress::P2, Activity::A2); // assume initial progress is stagnating

    do {

        const double current_cost = leader->upper_cost;

        const auto v = iter % history_length;
        const double history_cost = history_list[v];

        if (v == 0L) {
            history_list_metrics = calculate_statistical_indicators(history_list);

            ratio_successful_moves = num_successful_moves_per_history / static_cast<double>(history_length);

            flush_row_into_evol_log();
            num_successful_moves_per_history = 0.;
            q_epsilon = std::max(q_epsilon_min, q_epsilon * q_epsilon_decay);

            // save Q-table every history_length iterations
            // save_q_table(restart_idx, iter);
        }

        // ②. select and perform an action
        const int action = select_action(state);   // select the action based on the previous state
        const bool has_moved = leader->action_walk(history_cost, action);

        if (has_moved) {
            leader->export_individual(current);
            num_successful_moves_per_history++;
        }
        double candidate_cost = leader->upper_cost;
        best_upper_cost = std::min(best_upper_cost, candidate_cost);

        // idle judgement and counting
        idle_iter = candidate_cost >= current_cost ? idle_iter + 1 : 0;
        // update the history list
        history_list[v] = std::min(candidate_cost, history_cost);

        iter++;
        duration = std::chrono::high_resolution_clock::now() - start;

        if (has_moved && candidate_cost < best_upper_cost * low_opt_trigger_margin) {
            follower->run(current);
            if (current->lower_cost < global_best->lower_cost) {
                *global_best = *current;
            }
        }

        // ③ define reward
        const double reward = has_moved ? 1.0 : 0.0; // reward can be 1 if LA rule accepts the move, 0 otherwise

        // ④ currently, the actual value change can be got in this round; we can calculate the progress now
        const double delta = (current_cost - candidate_cost) / std::max(1.0, std::abs(current_cost));
        const Progress prog = classify_progress(delta);
        const Activity act = classify_activity(ratio_successful_moves);
        const int next_state = to_state_index(prog, act);

        // Plan A.
        // prog = classify_progress(delta);

        // Plan B. smooth the progress classification using recent surrogate deltas
        // recent_surrogate_deltas.push(delta);
        // prog = classify_progress(recent_surrogate_deltas.average());

        // Plan C. combine the two above
        // const double smoothed = 0.5 * delta + 0.5 * recent_surrogate_deltas.average();
        // prog = classify_progress(smoothed);

        // ⑤ update Q table using the (state, action) at t iterations
        update_q(state, action, reward, next_state);

        // ⑥ update state, move on to the next iteration
        state = next_state;

        within_budget = stop_criteria == 0 ? !stop_criteria_max_evals() : !stop_criteria_max_exec_time(duration);
    } while ((iter < 100'000L || idle_iter < iter / 50) && ratio_successful_moves > 0.001 && within_budget);

    ++restart_idx;
}

double Lahc::run() {
    // Initialize time variables
    start = std::chrono::high_resolution_clock::now();
    duration = std::chrono::duration<double>::zero();

    if (enable_logging) {
        open_log_for_evolution();  // Open log if logging is enabled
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

    // The refinement step is not necessary
    follower->refine(global_best.get());

    if (enable_logging) {
        flush_row_into_evol_log();
        close_log_for_evolution();  // Close log if logging is enabled
        save_log_for_solution();    // Save the log if logging is enabled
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
    log_evolution << "iters,global_best,min,max,mean,std,ratio_moves,evals,time\n";
}

void Lahc::close_log_for_evolution() {
    log_evolution << oss_row_evol.str();
    oss_row_evol.clear();
    log_evolution.close();
}

void Lahc::flush_row_into_evol_log() {
    oss_row_evol << iter << ",";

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

int Lahc::select_action(const int state) {

    // 1. baseline: use the globally maintained epsilon
    double effective_eps = q_epsilon;

    // 2. compute progress & activity indices from the state id
    // state = progress * NumActivityStates + activity
    // with Progress ∈ {P0,P1,P2} and Activity ∈ {A0,A1,A2}
    constexpr int num_activity_states = 3; // A0, A1, A2
    const int progress_idx  = state / num_activity_states; // 0=P0, 1=P1, 2=P2
    const int activity_idx  = state % num_activity_states; // 0=A0, 1=A1, 2=A2

    // 3. detect strong stagnation (more conservative than before)
    bool stagnating = false;

    // Only consider boosting after some warm-up:
    // at least one history window has passed, so statistics are meaningful.
    if (iter > history_length) {

        const bool low_progress   = (progress_idx <= 1);   // P0 or P1
        const bool low_activity   = (activity_idx == 0);   // A0 only
        const bool long_idle      = (iter > 0 && idle_iter > iter / 50);
        const bool in_exploit_reg = (q_epsilon <= 0.2);    // already in low-epsilon phase

        // Condition 1: clearly stuck region: low progress + low activity + already exploiting
        if (low_progress && low_activity && in_exploit_reg) {
            stagnating = true;
        }

        // Condition 2: or your original idle-based stagnation detector says "stuck"
        if (long_idle) {
            stagnating = true;
        }
    }

    // 4. if stagnating, temporarily boost exploration
    if (stagnating) {
        // do NOT modify q_epsilon itself; only increase the effective epsilon
        constexpr double stagnation_eps = 0.5;   // can be adjusted later if needed
        effective_eps = std::max(effective_eps, stagnation_eps);
    }

    // 5. epsilon-greedy using effective_eps
    if (uniform_real_dist(random_engine) < effective_eps) {
        // explore
        std::uniform_int_distribution<int> dist_action(0, kNumActions - 1);
        return dist_action(random_engine);
    } else {
        // exploit
        double* row = q_table[state];
        return static_cast<int>(std::max_element(row, row + kNumActions) - row);
    }
}

void Lahc::update_q(const int s, const int a, const double reward, const int s_next) {
    // max_a' Q[s_next, a']
    const double max_next = *std::max_element(q_table[s_next], q_table[s_next] + kNumActions);

    double& qsa = q_table[s][a];
    qsa = qsa + q_alpha * (reward + q_gamma * max_next - qsa);
}

void Lahc::save_q_table(int restart_idx, long iter) const {
    const fs::path directory = fs::path(preprocessor->params.k_stats_path)
        / this->name
        / instance->instance_name_
        / to_string(seed);

    create_directories_if_not_exists(directory);

    const string file_name = "qtable." + instance->instance_name_ +
                             ".r" + to_string(restart_idx) +
                             ".it" + to_string(iter) + ".csv";

    ofstream qlog(directory / file_name);
    if (!qlog.is_open()) {
        cerr << "Error: cannot open Q-table log file." << endl;
        return;
    }

    qlog << fixed << setprecision(4);

    // Header
    qlog << "State,";
    for (int a = 0; a < kNumActions; ++a) {
        qlog << "A" << a;
        if (a < kNumActions - 1) qlog << ",";
    }
    qlog << "\n";

    // Data
    for (int s = 0; s < kNumStates; ++s) {
        qlog << "S" << s << ",";
        for (int a = 0; a < kNumActions; ++a) {
            qlog << q_table[s][a];
            if (a < kNumActions - 1) qlog << ",";
        }
        qlog << "\n";
    }

    qlog.close();
}
