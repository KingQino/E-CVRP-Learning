//
// Created by Codex on 13/03/2026.
//

#include "leader_migrating.hpp"

#include <chrono>
#include <cstring>
#include <iomanip>

LeaderMigrating::LeaderMigrating(std::mt19937& engine, Case *instance, Preprocessor *preprocessor)
    : Leader(engine, instance, preprocessor),
      op_selector(0, kNumOps - 1) {

    this->luby_iter = 1;
    this->max_chain_len = preprocessor->params.max_chain_length;

    ops = {
        &LeaderMigrating::op_relocate_intra,
        &LeaderMigrating::op_relocate_inter,
        &LeaderMigrating::op_swap_intra,
        &LeaderMigrating::op_swap_inter,
        &LeaderMigrating::op_2opt_intra,
        &LeaderMigrating::op_2opt_inter_h2h,
        &LeaderMigrating::op_2opt_inter_h2t,
        &LeaderMigrating::op_relocate_inter_empty
    };

    ops_no_cost = {
        &LeaderMigrating::op_relocate_intra_no_cost,
        &LeaderMigrating::op_relocate_inter_no_cost,
        &LeaderMigrating::op_swap_intra_no_cost,
        &LeaderMigrating::op_swap_inter_no_cost,
        &LeaderMigrating::op_2opt_intra_no_cost,
        &LeaderMigrating::op_2opt_inter_h2h_no_cost,
        &LeaderMigrating::op_2opt_inter_h2t_no_cost,
        &LeaderMigrating::op_relocate_inter_empty_no_cost
    };

    pool_routes_ = new int*[route_cap];
    pool_buf_ = new int[route_cap * node_cap];
    for (int r = 0; r < route_cap; ++r) {
        pool_routes_[r] = pool_buf_ + r * node_cap;
        std::memset(pool_routes_[r], 0, sizeof(int) * node_cap);
    }

    w_routes = new int*[route_cap];
    touched = new uint8_t[route_cap];
    std::memset(touched, 0, sizeof(uint8_t) * route_cap);
    w_num_nodes_per_route = new int[route_cap];
    std::memset(w_num_nodes_per_route, 0, sizeof(int) * route_cap);
    w_demand_sum_per_route = new int[route_cap];
    std::memset(w_demand_sum_per_route, 0, sizeof(int) * route_cap);

    best_routes_ = new int*[route_cap];
    best_buf_ = new int[route_cap * node_cap];
    for (int r = 0; r < route_cap; ++r) {
        best_routes_[r] = best_buf_ + r * node_cap;
        std::memset(best_routes_[r], 0, sizeof(int) * node_cap);
    }
    best_num_nodes_per_route_ = new int[route_cap];
    std::memset(best_num_nodes_per_route_, 0, sizeof(int) * route_cap);
    best_demand_sum_per_route_ = new int[route_cap];
    std::memset(best_demand_sum_per_route_, 0, sizeof(int) * route_cap);
}

LeaderMigrating::~LeaderMigrating() noexcept {
    delete[] pool_buf_;
    delete[] pool_routes_;
    delete[] w_routes;
    delete[] touched;
    delete[] w_num_nodes_per_route;
    delete[] w_demand_sum_per_route;
    delete[] best_buf_;
    delete[] best_routes_;
    delete[] best_num_nodes_per_route_;
    delete[] best_demand_sum_per_route_;
}

bool LeaderMigrating::neighbourhood_explore(Individual* ind, const double &history_val) {
    load_individual(ind);
    history_cost = history_val;
    base_ind_ = ind;

    w_num_routes = num_routes;
    w_upper_cost = upper_cost;

    std::memcpy(w_num_nodes_per_route, num_nodes_per_route, sizeof(int) * route_cap);
    std::memcpy(w_demand_sum_per_route, demand_sum_per_route, sizeof(int) * route_cap);
    std::memset(touched, 0, sizeof(uint8_t) * route_cap);
    for (int r = 0; r < w_num_routes; ++r) {
        w_routes[r] = routes[r];
    }

    bool has_any_moved = false;
    int last_moved_op = -1;
    int best_moved_op = -1;
    bool has_best_snapshot = false;

    const int chain_length = next_luby_length();
    const int edge_count = instance->num_customer_ + w_num_routes;
    const int threshold_chain_len = std::max(1, (edge_count + kWorstCostDistanceCallsPerMove - 1) / kWorstCostDistanceCallsPerMove);
    const bool use_no_cost_ops = chain_length > threshold_chain_len;
    const auto& op_table = use_no_cost_ops ? ops_no_cost : ops;

    for (int step = 0; step < chain_length; ++step) {
        const int op = op_selector(random_engine);
        const auto t0 = std::chrono::high_resolution_clock::now();
        const bool has_moved = (this->*op_table[op])();
        op_time_sec[op] += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        ++op_call_counts[op];

        if (has_moved) {
            has_any_moved = true;
            last_moved_op = op;
            if (!use_no_cost_ops && (!has_best_snapshot || w_upper_cost < best_upper_cost_ - EPSILON)) {
                save_best_snapshot();
                best_moved_op = op;
                has_best_snapshot = true;
            }
        }
    }

    if (!has_any_moved) return false;

    int accepted_op = last_moved_op;

    if (use_no_cost_ops) {
        w_upper_cost = instance->calculate_total_dist_follower(w_routes, w_num_routes, w_num_nodes_per_route);
        instance->evals_ += (instance->num_customer_ + w_num_routes) / static_cast<double>(instance->problem_size_);
    } else if (has_best_snapshot) {
        restore_best_snapshot();
        accepted_op = best_moved_op;
    }

    const double change = w_upper_cost - upper_cost;
    if (!accept(AcceptRule::Late, change)) return false;

    materialize_working_solution(ind);
    if (accepted_op >= 0) ++op_accept_counts[accepted_op];
    return true;
}

void LeaderMigrating::materialize_working_solution(Individual* ind) {
    ind->upper_cost = w_upper_cost;
    ind->num_routes = w_num_routes;
    std::memcpy(ind->num_nodes_per_route, w_num_nodes_per_route, sizeof(int) * route_cap);
    std::memcpy(ind->demand_sum_per_route, w_demand_sum_per_route, sizeof(int) * route_cap);

    if (ind != base_ind_) {
        for (int r = 0; r < w_num_routes; ++r) {
            std::memcpy(ind->routes[r], w_routes[r], sizeof(int) * node_cap);
        }
        return;
    }

    for (int r = 0; r < w_num_routes; ++r) {
        ensure_writable(r);
    }
    for (int r = 0; r < w_num_routes; ++r) {
        std::memcpy(ind->routes[r], w_routes[r], sizeof(int) * node_cap);
    }
}

void LeaderMigrating::save_best_snapshot() {
    best_num_routes_ = w_num_routes;
    best_upper_cost_ = w_upper_cost;

    std::memcpy(best_num_nodes_per_route_, w_num_nodes_per_route, sizeof(int) * route_cap);
    std::memcpy(best_demand_sum_per_route_, w_demand_sum_per_route, sizeof(int) * route_cap);

    for (int r = 0; r < best_num_routes_; ++r) {
        std::memcpy(best_routes_[r], w_routes[r], sizeof(int) * node_cap);
    }
}

void LeaderMigrating::restore_best_snapshot() {
    w_num_routes = best_num_routes_;
    w_upper_cost = best_upper_cost_;

    std::memcpy(w_num_nodes_per_route, best_num_nodes_per_route_, sizeof(int) * route_cap);
    std::memcpy(w_demand_sum_per_route, best_demand_sum_per_route_, sizeof(int) * route_cap);

    std::memset(touched, 0, sizeof(uint8_t) * route_cap);
    for (int r = 0; r < w_num_routes; ++r) {
        w_routes[r] = best_routes_[r];
        touched[r] = 1;
    }
}

void LeaderMigrating::write_operator_profile(std::ostream& os) const {
    os << "leader_migrating_operator_profile\n";
    os << std::left
       << std::setw(24) << "operator"
       << std::right
       << std::setw(10) << "calls"
       << std::setw(10) << "accepts"
       << std::setw(16) << "accept_rate(%)"
       << std::setw(14) << "time_sec"
       << std::setw(16) << "avg_us/call"
       << "\n";
    os << std::string(90, '-') << "\n";

    for (int op = 0; op < kNumOps; ++op) {
        const long calls = op_call_counts[op];
        const long accepts = op_accept_counts[op];
        const double accept_rate_pct = calls > 0 ? (100.0 * static_cast<double>(accepts) / static_cast<double>(calls)) : 0.0;
        const double avg_us_per_call = calls > 0 ? (1e6 * op_time_sec[op] / static_cast<double>(calls)) : 0.0;

        os << std::left << std::setw(24) << kOpLabels[op]
           << std::right
           << std::setw(10) << calls
           << std::setw(10) << accepts
           << std::setw(16) << std::fixed << std::setprecision(3) << accept_rate_pct
           << std::setw(14) << std::fixed << std::setprecision(6) << op_time_sec[op]
           << std::setw(16) << std::fixed << std::setprecision(3) << avg_us_per_call
           << "\n";
    }
}

bool LeaderMigrating::op_relocate_intra() {
    return perform_intra_move(&LeaderMigrating::node_relocate_intra); // M1
}
bool LeaderMigrating::op_relocate_inter() {
    return perform_inter_move(&LeaderMigrating::node_relocate_inter); // M2
}
bool LeaderMigrating::op_swap_intra() {
    return perform_intra_move(&LeaderMigrating::node_swap_intra);     // M3
}
bool LeaderMigrating::op_swap_inter() {
    return perform_inter_move(&LeaderMigrating::node_swap_inter);     // M4
}
bool LeaderMigrating::op_2opt_intra() {
    return perform_intra_move(&LeaderMigrating::two_opt_intra);       // M5
}
bool LeaderMigrating::op_2opt_inter_h2h() {
    return perform_inter_move(&LeaderMigrating::two_opt_inter_head_to_head);  // M6
}
bool LeaderMigrating::op_2opt_inter_h2t() {
    return perform_inter_move(&LeaderMigrating::two_opt_inter_head_to_tail);  // M7
}
bool LeaderMigrating::op_relocate_inter_empty() {
    return perform_inter_move_with_empty_route(&LeaderMigrating::node_relocate_inter_with_empty_route); // M8
}

bool LeaderMigrating::op_relocate_intra_no_cost() {
    return perform_intra_move(&LeaderMigrating::node_relocate_intra_direct); // M1
}
bool LeaderMigrating::op_relocate_inter_no_cost() {
    return perform_inter_move(&LeaderMigrating::node_relocate_inter_direct); // M2
}
bool LeaderMigrating::op_swap_intra_no_cost() {
    return perform_intra_move(&LeaderMigrating::node_swap_intra_direct); // M3
}
bool LeaderMigrating::op_swap_inter_no_cost() {
    return perform_inter_move(&LeaderMigrating::node_swap_inter_direct); // M4
}
bool LeaderMigrating::op_2opt_intra_no_cost() {
    return perform_intra_move(&LeaderMigrating::two_opt_intra_direct); // M5
}
bool LeaderMigrating::op_2opt_inter_h2h_no_cost() {
    return perform_inter_move(&LeaderMigrating::two_opt_inter_head_to_head_direct); // M6
}
bool LeaderMigrating::op_2opt_inter_h2t_no_cost() {
    return perform_inter_move(&LeaderMigrating::two_opt_inter_head_to_tail_direct); // M7
}
bool LeaderMigrating::op_relocate_inter_empty_no_cost() {
    return perform_inter_move_with_empty_route(&LeaderMigrating::node_relocate_inter_with_empty_route_direct); // M8
}

bool LeaderMigrating::perform_intra_move(const IntraMemFn fn) {
    if (w_num_routes < 1) return false;

    dist_route.param(Param(0, w_num_routes - 1));
    const int r = dist_route(random_engine);
    ensure_writable(r);

    return (this->*fn)(w_routes[r], w_num_nodes_per_route[r]);
}

bool LeaderMigrating::perform_inter_move(const InterMemFn fn) {
    if (w_num_routes <= 1) return false;

    dist_route.param(Param(0, w_num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    ensure_writable(r1);
    ensure_writable(r2);

    const bool is_moved = (this->*fn)(w_routes[r1], w_routes[r2], w_num_nodes_per_route[r1], w_num_nodes_per_route[r2],
        w_demand_sum_per_route[r1], w_demand_sum_per_route[r2]);

    if (is_moved) {
        clean_empty_routes(r1, r2);
    }

    return is_moved;
}

bool LeaderMigrating::perform_inter_move_with_empty_route(const InterMemFn fn) {
    if (w_num_routes < 1 || w_num_routes >= route_cap) return false;

    dist_route.param(Param(0, w_num_routes - 1));
    const int r1 = dist_route(random_engine);
    const int r2 = w_num_routes;

    ensure_writable(r1);
    ensure_empty_writable(r2);

    const bool is_moved = (this->*fn)(w_routes[r1], w_routes[r2], w_num_nodes_per_route[r1], w_num_nodes_per_route[r2],
        w_demand_sum_per_route[r1], w_demand_sum_per_route[r2]);

    if (is_moved) w_num_routes++;

    return is_moved;
}

void LeaderMigrating::clean_empty_routes(const int r1, const int r2) {
    auto remove_if_empty = [&](const int route) {
        if (w_demand_sum_per_route[route] == 0 && w_num_routes > 0) {
            const int last = w_num_routes - 1;

            std::swap(w_routes[route], w_routes[last]);
            std::swap(w_demand_sum_per_route[route], w_demand_sum_per_route[last]);
            std::swap(w_num_nodes_per_route[route], w_num_nodes_per_route[last]);
            std::swap(touched[route], touched[last]);
            std::swap(pool_routes_[route], pool_routes_[last]);

            if (touched[last]) {
                std::memset(w_routes[last], 0, sizeof(int) * node_cap);
            }
            w_num_nodes_per_route[last] = 0;
            w_demand_sum_per_route[last] = 0;
            touched[last] = 0;

            w_num_routes--;
        }
    };

    if (w_demand_sum_per_route[r1] == 0 || w_demand_sum_per_route[r2] == 0) {
        const int empty_r = w_demand_sum_per_route[r1] == 0 ? r1 : r2;
        remove_if_empty(empty_r);
    }

    std::fill(w_num_nodes_per_route + w_num_routes, w_num_nodes_per_route + route_cap, 0);
    std::fill(w_demand_sum_per_route + w_num_routes, w_demand_sum_per_route + route_cap, 0);
    std::fill(touched + w_num_routes, touched + route_cap, 0);
}

bool LeaderMigrating::node_relocate_intra(int *route, int length) {
    if (length <= 4) return false;

    dist_i.param(Param(1, length - 2));
    const int i = dist_i(random_engine);
    dist_j.param(Param(1, length - 3));
    const int t = dist_j(random_engine);
    const int j = (t >= i) ? (t + 1) : t;

    double original_cost, modified_cost;
    if (i < j) {
        original_cost = instance->get_distance(route[i - 1], route[i]) +
                        instance->get_distance(route[i], route[i + 1]) +
                        instance->get_distance(route[j], route[j + 1]);
        modified_cost = instance->get_distance(route[i - 1], route[i + 1]) +
                        instance->get_distance(route[j], route[i]) +
                        instance->get_distance(route[i], route[j + 1]);
    } else {
        original_cost = instance->get_distance(route[i - 1], route[i]) +
                        instance->get_distance(route[i], route[i + 1]) +
                        instance->get_distance(route[j - 1], route[j]);
        modified_cost = instance->get_distance(route[j - 1], route[i]) +
                        instance->get_distance(route[i], route[j]) +
                        instance->get_distance(route[i - 1], route[i + 1]);
    }

    const double change = modified_cost - original_cost;
    relocate_pos(route, i, j);
    w_upper_cost += change;

    return true;
}

bool LeaderMigrating::node_relocate_inter(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    int count_possible_r1_idx = 0;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            ++count_possible_r1_idx;
        }
    }
    if (count_possible_r1_idx == 0) return false;

    dist_i.param(Param(0, count_possible_r1_idx - 1));
    int pick = dist_i(random_engine);

    int i_selected = -1;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            if (pick-- == 0) { i_selected = i; break; }
        }
    }
    const int i = i_selected;
    dist_j.param(Param(0, length2 - 2));
    const int j = dist_j(random_engine);

    const double original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                                 instance->get_distance(route1[i], route1[i + 1]) +
                                 instance->get_distance(route2[j], route2[j + 1]);
    const double modified_cost = instance->get_distance(route1[i - 1], route1[i + 1]) +
                                 instance->get_distance(route2[j], route1[i]) +
                                 instance->get_distance(route1[i], route2[j + 1]);

    const double change = modified_cost - original_cost;
    const int x = route1[i];
    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);
    for (int q = length2; q > j + 1; q--) {
        route2[q] = route2[q - 1];
    }
    route2[j + 1] = x;
    length2++;
    loading2 += instance->get_customer_demand_(x);
    w_upper_cost += change;

    return true;
}

bool LeaderMigrating::node_swap_intra(int *route, int length) {
    if (length < 6) return false;

    dist_i.param(Param(1, length - 4));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 2, length - 2));
    const int j = dist_j(random_engine);

    const double original_cost = instance->get_distance(route[i - 1], route[i]) +
                                 instance->get_distance(route[i], route[i + 1]) +
                                 instance->get_distance(route[j - 1], route[j]) +
                                 instance->get_distance(route[j], route[j + 1]);
    const double modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                 instance->get_distance(route[j], route[i + 1]) +
                                 instance->get_distance(route[j - 1], route[i]) +
                                 instance->get_distance(route[i], route[j + 1]);

    const double change = modified_cost - original_cost;
    swap(route[i], route[j]);
    w_upper_cost += change;

    return true;
}

bool LeaderMigrating::node_swap_inter(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    int chosen_i = -1, chosen_j = -1;
    int64_t seen = 0;

    for (int i = 1; i <= length1 - 2; ++i) {
        const int demand_i = instance->get_customer_demand_(route1[i]);
        for (int j = 1; j <= length2 - 2; ++j) {
            const int demand_j = instance->get_customer_demand_(route2[j]);
            if (loading1 - demand_i + demand_j > instance->max_vehicle_capa_) continue;
            if (loading2 - demand_j + demand_i > instance->max_vehicle_capa_) continue;

            ++seen;
            dist_j.param(Param(1, static_cast<int>(seen)));
            if (dist_j(random_engine) == 1) {
                chosen_i = i;
                chosen_j = j;
            }
        }
    }

    if (chosen_i < 0) return false;

    const int i = chosen_i;
    const int j = chosen_j;
    const int demand_I = instance->get_customer_demand_(route1[i]);
    const int demand_J = instance->get_customer_demand_(route2[j]);

    const double original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                                 instance->get_distance(route1[i], route1[i + 1]) +
                                 instance->get_distance(route2[j - 1], route2[j]) +
                                 instance->get_distance(route2[j], route2[j + 1]);
    const double modified_cost = instance->get_distance(route1[i - 1], route2[j]) +
                                 instance->get_distance(route2[j], route1[i + 1]) +
                                 instance->get_distance(route2[j - 1], route1[i]) +
                                 instance->get_distance(route1[i], route2[j + 1]);

    const double change = modified_cost - original_cost;
    swap(route1[i], route2[j]);
    loading1 = loading1 - demand_I + demand_J;
    loading2 = loading2 - demand_J + demand_I;
    w_upper_cost += change;

    return true;
}

bool LeaderMigrating::two_opt_intra(int *route, int length) {
    if (length < 5) return false;

    dist_i.param(Param(1, length - 3));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 1, length - 2));
    const int j = dist_j(random_engine);

    const double original_cost = instance->get_distance(route[i - 1], route[i]) +
                                 instance->get_distance(route[j], route[j + 1]);
    const double modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                 instance->get_distance(route[i], route[j + 1]);

    const double change = modified_cost - original_cost;
    reverse(route + i, route + j + 1);
    w_upper_cost += change;

    return true;
}

bool LeaderMigrating::two_opt_inter_head_to_head(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int chosen_n2 = -1;
    int chosen_partial_dem_r2 = 0;
    int partial_dem_r2 = 0;
    int seen = 0;

    // Sample one feasible n2 uniformly.
    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + partial_dem_r2 > instance->max_vehicle_capa_ ||
            loading1 - partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_) {
            continue;
        }

        ++seen;
        dist_j.param(Param(1, seen));
        if (dist_j(random_engine) == 1) {
            chosen_n2 = n2;
            chosen_partial_dem_r2 = partial_dem_r2;
        }
    }

    if (chosen_n2 < 0) return false;

    const int n2 = chosen_n2;
    const int dem_r2_prefix = chosen_partial_dem_r2;

    const double original_cost = instance->get_distance(route1[n1], route1[n1 + 1]) +
                                 instance->get_distance(route2[n2], route2[n2 + 1]);
    const double modified_cost = instance->get_distance(route1[n1], route2[n2]) +
                                 instance->get_distance(route1[n1 + 1], route2[n2 + 1]);

    const double change = modified_cost - original_cost;
    w_upper_cost += change;
    memcpy(temp_r1, route1, sizeof(int) * node_cap);
    int counter1 = n1 + 1;
    for (int i = n2; i >= 0; i--) {
        route1[counter1++] = route2[i];
    }
    int counter2 = 0;
    for (int i = length1 - 1; i >= n1 + 1; i--) {
        temp_r2[counter2++] = temp_r1[i];
    }
    for (int i = n2 + 1; i < length2; i++) {
        temp_r2[counter2++] = route2[i];
    }
    memcpy(route2, temp_r2, sizeof(int) * node_cap);
    length1 = counter1;
    length2 = counter2;
    const int new_dem_sum_1 = partial_dem_r1 + dem_r2_prefix;
    const int new_dem_sum_2 = loading1 - partial_dem_r1 + loading2 - dem_r2_prefix;
    loading1 = new_dem_sum_1;
    loading2 = new_dem_sum_2;

    std::fill(route1 + length1, route1 + node_cap, 0);
    std::fill(route2 + length2, route2 + node_cap, 0);

    return true;
}

bool LeaderMigrating::two_opt_inter_head_to_tail(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int chosen_n2 = -1;
    int chosen_partial_dem_r2 = 0;
    int partial_dem_r2 = 0;
    int seen = 0;

    // Sample one feasible n2 uniformly.
    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_ ||
            partial_dem_r2 + loading1 - partial_dem_r1 > instance->max_vehicle_capa_) {
            continue;
        }

        ++seen;
        dist_j.param(Param(1, seen));
        if (dist_j(random_engine) == 1) {
            chosen_n2 = n2;
            chosen_partial_dem_r2 = partial_dem_r2;
        }
    }

    if (chosen_n2 < 0) return false;

    const int n2 = chosen_n2;
    const int dem_r2_prefix = chosen_partial_dem_r2;

    const double original_cost = instance->get_distance(route1[n1], route1[n1 + 1]) +
                                 instance->get_distance(route2[n2], route2[n2 + 1]);
    const double modified_cost = instance->get_distance(route1[n1], route2[n2 + 1]) +
                                 instance->get_distance(route2[n2], route1[n1 + 1]);

    const double change = modified_cost - original_cost;
    w_upper_cost += change;
    memcpy(temp_r1, route1, sizeof(int) * node_cap);
    int counter1 = n1 + 1;
    for (int i = n2 + 1; i < length2; i++) {
        route1[counter1++] = route2[i];
    }
    int counter2 = n2 + 1;
    for (int i = n1 + 1; i < length1; i++) {
        route2[counter2++] = temp_r1[i];
    }
    length1 = counter1;
    length2 = counter2;
    const int new_dem_sum_1 = partial_dem_r1 + loading2 - dem_r2_prefix;
    const int new_dem_sum_2 = dem_r2_prefix + loading1 - partial_dem_r1;
    loading1 = new_dem_sum_1;
    loading2 = new_dem_sum_2;

    std::fill(route1 + length1, route1 + node_cap, 0);
    std::fill(route2 + length2, route2 + node_cap, 0);

    return true;
}

bool LeaderMigrating::node_relocate_inter_with_empty_route(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 4 || length2 != 0) return false;
    const int depot = instance->depot_;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];

    const double original_cost = instance->get_distance(route1[i - 1], x) +
                                 instance->get_distance(x, route1[i + 1]);
    const double modified_cost = instance->get_distance(route1[i - 1], route1[i + 1]) +
                                 instance->get_distance(depot, x) +
                                 instance->get_distance(x, depot);

    const double change = modified_cost - original_cost;
    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);

    route2[0] = depot;
    route2[1] = x;
    route2[2] = depot;
    length2 = 3;
    loading2 = instance->get_customer_demand_(x);
    w_upper_cost += change;

    return true;
}

bool LeaderMigrating::node_relocate_intra_direct(int *route, int length) {
    if (length <= 4) return false;

    dist_i.param(Param(1, length - 2));
    const int i = dist_i(random_engine);
    dist_j.param(Param(1, length - 3));
    const int t = dist_j(random_engine);
    const int j = (t >= i) ? (t + 1) : t;

    relocate_pos(route, i, j);
    return true;
}

bool LeaderMigrating::node_relocate_inter_direct(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    int count_possible_r1_idx = 0;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            ++count_possible_r1_idx;
        }
    }
    if (count_possible_r1_idx == 0) return false;

    dist_i.param(Param(0, count_possible_r1_idx - 1));
    int pick = dist_i(random_engine);

    int i_selected = -1;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            if (pick-- == 0) { i_selected = i; break; }
        }
    }
    const int i = i_selected;
    dist_j.param(Param(0, length2 - 2));
    const int j = dist_j(random_engine);

    const int x = route1[i];
    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);
    for (int q = length2; q > j + 1; q--) {
        route2[q] = route2[q - 1];
    }
    route2[j + 1] = x;
    length2++;
    loading2 += instance->get_customer_demand_(x);

    return true;
}

bool LeaderMigrating::node_swap_intra_direct(int *route, int length) {
    if (length < 6) return false;

    dist_i.param(Param(1, length - 4));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 2, length - 2));
    const int j = dist_j(random_engine);

    std::swap(route[i], route[j]);
    return true;
}

bool LeaderMigrating::node_swap_inter_direct(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    int chosen_i = -1;
    int chosen_j = -1;
    int64_t seen = 0;

    for (int i = 1; i <= length1 - 2; ++i) {
        const int demand_i = instance->get_customer_demand_(route1[i]);
        for (int j = 1; j <= length2 - 2; ++j) {
            const int demand_j = instance->get_customer_demand_(route2[j]);
            if (loading1 - demand_i + demand_j > instance->max_vehicle_capa_) continue;
            if (loading2 - demand_j + demand_i > instance->max_vehicle_capa_) continue;

            ++seen;
            dist_j.param(Param(1, static_cast<int>(seen)));
            if (dist_j(random_engine) == 1) {
                chosen_i = i;
                chosen_j = j;
            }
        }
    }

    if (chosen_i < 0) return false;

    const int i = chosen_i;
    const int j = chosen_j;
    const int demand_i = instance->get_customer_demand_(route1[i]);
    const int demand_j = instance->get_customer_demand_(route2[j]);

    std::swap(route1[i], route2[j]);
    loading1 = loading1 - demand_i + demand_j;
    loading2 = loading2 - demand_j + demand_i;

    return true;
}

bool LeaderMigrating::two_opt_intra_direct(int *route, int length) {
    if (length < 5) return false;

    dist_i.param(Param(1, length - 3));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 1, length - 2));
    const int j = dist_j(random_engine);

    std::reverse(route + i, route + j + 1);
    return true;
}

bool LeaderMigrating::two_opt_inter_head_to_head_direct(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int chosen_n2 = -1;
    int chosen_partial_dem_r2 = 0;
    int partial_dem_r2 = 0;
    int seen = 0;

    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + partial_dem_r2 > instance->max_vehicle_capa_ ||
            loading1 - partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_) {
            continue;
        }

        ++seen;
        dist_j.param(Param(1, seen));
        if (dist_j(random_engine) == 1) {
            chosen_n2 = n2;
            chosen_partial_dem_r2 = partial_dem_r2;
        }
    }

    if (chosen_n2 < 0) return false;

    const int n2 = chosen_n2;
    const int dem_r2_prefix = chosen_partial_dem_r2;

    std::memcpy(temp_r1, route1, sizeof(int) * node_cap);
    int counter1 = n1 + 1;
    for (int i = n2; i >= 0; i--) {
        route1[counter1++] = route2[i];
    }
    int counter2 = 0;
    for (int i = length1 - 1; i >= n1 + 1; i--) {
        temp_r2[counter2++] = temp_r1[i];
    }
    for (int i = n2 + 1; i < length2; i++) {
        temp_r2[counter2++] = route2[i];
    }
    std::memcpy(route2, temp_r2, sizeof(int) * node_cap);
    length1 = counter1;
    length2 = counter2;
    const int new_dem_sum_1 = partial_dem_r1 + dem_r2_prefix;
    const int new_dem_sum_2 = loading1 - partial_dem_r1 + loading2 - dem_r2_prefix;
    loading1 = new_dem_sum_1;
    loading2 = new_dem_sum_2;

    std::fill(route1 + length1, route1 + node_cap, 0);
    std::fill(route2 + length2, route2 + node_cap, 0);

    return true;
}

bool LeaderMigrating::two_opt_inter_head_to_tail_direct(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int chosen_n2 = -1;
    int chosen_partial_dem_r2 = 0;
    int partial_dem_r2 = 0;
    int seen = 0;

    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_ ||
            partial_dem_r2 + loading1 - partial_dem_r1 > instance->max_vehicle_capa_) {
            continue;
        }

        ++seen;
        dist_j.param(Param(1, seen));
        if (dist_j(random_engine) == 1) {
            chosen_n2 = n2;
            chosen_partial_dem_r2 = partial_dem_r2;
        }
    }

    if (chosen_n2 < 0) return false;

    const int n2 = chosen_n2;
    const int dem_r2_prefix = chosen_partial_dem_r2;

    std::memcpy(temp_r1, route1, sizeof(int) * node_cap);
    int counter1 = n1 + 1;
    for (int i = n2 + 1; i < length2; i++) {
        route1[counter1++] = route2[i];
    }
    int counter2 = n2 + 1;
    for (int i = n1 + 1; i < length1; i++) {
        route2[counter2++] = temp_r1[i];
    }
    length1 = counter1;
    length2 = counter2;
    const int new_dem_sum_1 = partial_dem_r1 + loading2 - dem_r2_prefix;
    const int new_dem_sum_2 = dem_r2_prefix + loading1 - partial_dem_r1;
    loading1 = new_dem_sum_1;
    loading2 = new_dem_sum_2;

    std::fill(route1 + length1, route1 + node_cap, 0);
    std::fill(route2 + length2, route2 + node_cap, 0);

    return true;
}

bool LeaderMigrating::node_relocate_inter_with_empty_route_direct(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 4 || length2 != 0) return false;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];

    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);

    route2[1] = x;
    length2 = 3;
    loading2 += instance->get_customer_demand_(x);

    return true;
}

int LeaderMigrating::luby_value_u64(uint64_t i) noexcept {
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

int LeaderMigrating::next_luby_length() {
    const int v = luby_value_u64(luby_iter);
    ++luby_iter;
    return std::min(v, max_chain_len);
}
