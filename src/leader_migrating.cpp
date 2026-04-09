//
// Created by Codex on 13/03/2026.
//

#include "leader_migrating.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>

LeaderMigrating::LeaderMigrating(std::mt19937& engine, Case *instance, Preprocessor *preprocessor)
    : Leader(engine, instance, preprocessor),
      op_selector(0, kNumOps - 1),
      perturb_light_op_selector(0, kNumLightPerturbOps - 1),
      perturb_moderate_op_selector(0, kNumModeratePerturbOps - 1),
      perturb_op_selector(0, kNumPerturbOps - 1) {

    this->max_attempts = preprocessor->params.max_attempts;
    this->max_chain_len = preprocessor->params.max_chain_length;
    this->enable_op_profile = preprocessor->params.enable_logging;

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

    perturb_ops_no_cost = {
        &LeaderMigrating::op_relocate_inter_no_cost,
        &LeaderMigrating::op_swap_inter_no_cost,
        &LeaderMigrating::op_2opt_inter_h2h_no_cost,
        &LeaderMigrating::op_2opt_inter_h2t_no_cost,
        &LeaderMigrating::op_relocate_inter_empty_no_cost,
        &LeaderMigrating::op_relocate2_inter_empty_no_cost,
        &LeaderMigrating::op_relocate3_inter_empty_no_cost
    };

    perturb_light_ops = {
        &LeaderMigrating::op_relocate_intra_light,
        &LeaderMigrating::op_relocate_inter_light,
        &LeaderMigrating::op_swap_intra_light,
        &LeaderMigrating::op_swap_inter_light,
        &LeaderMigrating::op_2opt_intra_light
    };

    perturb_moderate_ops = {
        &LeaderMigrating::op_relocate_inter_light,
        &LeaderMigrating::op_swap_inter_light,
        &LeaderMigrating::op_2opt_inter_h2h_light,
        &LeaderMigrating::op_2opt_inter_h2t_light,
        &LeaderMigrating::op_relocate_inter_with_empty_route_light
    };

    w_routes = new int*[route_cap];
    for (int r = 0; r < route_cap; ++r) {
        w_routes[r] = new int[node_cap];
        std::memset(w_routes[r], 0, sizeof(int) * node_cap);
    }
    w_num_nodes_per_route = new int[route_cap];
    std::memset(w_num_nodes_per_route, 0, sizeof(int) * route_cap);
    w_demand_sum_per_route = new int[route_cap];
    std::memset(w_demand_sum_per_route, 0, sizeof(int) * route_cap);
    w_touched_route.assign(static_cast<size_t>(route_cap), 0);
}

LeaderMigrating::~LeaderMigrating() noexcept {
    for (int r = 0; r < route_cap; ++r) {
        delete[] w_routes[r];
    }
    delete[] w_routes;
    delete[] w_num_nodes_per_route;
    delete[] w_demand_sum_per_route;
}

bool LeaderMigrating::neighbourhood_explore(Individual* ind, const double &history_val) {
    load_individual(ind);
    history_cost = history_val;

    const int op = op_selector(random_engine);
    bool has_moved;
    if (enable_op_profile) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        has_moved = (this->*ops[op])();
        op_time_sec[op] += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        ++op_call_counts[op];
        if (has_moved) ++op_accept_counts[op];
    } else {
        has_moved = (this->*ops[op])();
    }

    if (has_moved) export_individual(ind);
    return has_moved;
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

bool LeaderMigrating::perform_intra_move(const IntraMemFn fn) {
    if (num_routes < 1) return false;

    bool is_moved = false;
    int search_depth = 0;

    dist_route.param(Param(0, num_routes - 1));
    while (!is_moved && search_depth < max_attempts) {
        const int r = dist_route(random_engine);

        is_moved = (this->*fn)(routes[r], num_nodes_per_route[r], AcceptRule::Late);
        search_depth++;
    }

    return is_moved;
}

bool LeaderMigrating::perform_inter_move(const InterMemFn fn) {
    if (num_routes <= 1) return false;

    bool is_moved = false;
    int search_depth = 0;

    auto set_route_dist_param = [&](){
        dist_route.param(Param(0, num_routes - 1));
    };
    set_route_dist_param();

    while (!is_moved && search_depth < max_attempts) {
        const int r1 = dist_route(random_engine);
        int r2;
        do {
            r2 = dist_route(random_engine);
        } while (r1 == r2);

        is_moved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
                            demand_sum_per_route[r1], demand_sum_per_route[r2], AcceptRule::Late);

        if (is_moved) {
            clean_empty_routes(r1, r2);
            set_route_dist_param();
        }

        search_depth++;
    }

    return is_moved;
}

bool LeaderMigrating::perform_inter_move_with_empty_route(const InterMemFn fn) {
    if (num_routes < 1) return false;

    bool is_moved = false;
    int search_depth = 0;

    while (!is_moved && search_depth < max_attempts) {
        dist_route.param(Param(0, num_routes - 1));
        const int r1 = dist_route(random_engine);
        const int r2 = num_routes;

        is_moved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
            demand_sum_per_route[r1], demand_sum_per_route[r2], AcceptRule::Late);

        if (is_moved) num_routes++;

        search_depth++;
    }

    return is_moved;
}

void LeaderMigrating::clean_empty_routes(const int r1, const int r2) {
    auto remove_if_empty = [&](const int route) {
        if (demand_sum_per_route[route] == 0 && num_routes > 0) {
            const int last = num_routes - 1;
            std::swap(routes[route], routes[last]);
            std::swap(demand_sum_per_route[route], demand_sum_per_route[last]);
            std::swap(num_nodes_per_route[route], num_nodes_per_route[last]);
            memset(routes[last], 0, sizeof(int) * node_cap);
            num_nodes_per_route[last] = 0;
            num_routes--;
        }
    };

    if (demand_sum_per_route[r1] == 0 || demand_sum_per_route[r2] == 0) {
        const int empty_r = demand_sum_per_route[r1] == 0 ? r1 : r2;
        remove_if_empty(empty_r);
    }

    std::fill(num_nodes_per_route + num_routes, num_nodes_per_route + route_cap, 0);
    std::fill(demand_sum_per_route + num_routes, demand_sum_per_route + route_cap, 0);
}

bool LeaderMigrating::node_relocate_intra(int *route, int length, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

    relocate_pos(route, i, j);
    upper_cost += change;

    return true;
}

bool LeaderMigrating::node_relocate_inter(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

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
    upper_cost += change;

    return true;
}

bool LeaderMigrating::node_swap_intra(int *route, int length, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

    swap(route[i], route[j]);
    upper_cost += change;

    return true;
}

bool LeaderMigrating::node_swap_inter(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

    swap(route1[i], route2[j]);
    loading1 = loading1 - demand_I + demand_J;
    loading2 = loading2 - demand_J + demand_I;
    upper_cost += change;

    return true;
}

bool LeaderMigrating::two_opt_intra(int *route, int length, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

    reverse(route + i, route + j + 1);
    upper_cost += change;

    return true;
}

bool LeaderMigrating::two_opt_inter_head_to_head(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

    upper_cost += change;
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
    int &loading2, AcceptRule rule) {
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
    if (!accept(rule, change)) return false;

    upper_cost += change;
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
    int &loading1, int &loading2, AcceptRule rule) {
    if (length1 < 4 || length2 != 0) return false;

    bool has_moved = false;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];

    const double original_cost = instance->get_distance(route1[i - 1], x) +
                                 instance->get_distance(x, route1[i + 1]);
    const double modified_cost = instance->get_distance(route1[i - 1], route1[i + 1]) +
                                 instance->get_distance(route2[0], x) +
                                 instance->get_distance(x, route2[1]);

    const double change = modified_cost - original_cost;
    if (accept(rule, change)) {
        for (int p = i; p < length1 - 1; p++) {
            route1[p] = route1[p + 1];
        }
        length1--;
        loading1 -= instance->get_customer_demand_(x);

        route2[1] = x;
        length2 = 3;
        loading2 += instance->get_customer_demand_(x);
        upper_cost += change;

        has_moved = true;
    }

    return has_moved;
}

void LeaderMigrating::perturb(Individual *ind) {
    load_ind_to_working_state(ind);

    int successful_steps = 0;

    while (successful_steps < max_chain_len) {
        constexpr int perturb_step_retries = 20;
        bool has_moved = false;
        int search_depth = 0;

        while (!has_moved && search_depth < perturb_step_retries) {
            const int op = perturb_op_selector(random_engine);
            has_moved = (this->*perturb_ops_no_cost[op])();
            ++search_depth;
        }

        if (!has_moved) {
            continue;
        }

        ++successful_steps;
    }

    w_upper_cost = instance->calculate_total_dist_follower(w_routes, w_num_routes, w_num_nodes_per_route);
    instance->evals_ += (instance->num_customer_ + w_num_routes) / static_cast<double>(instance->problem_size_);

    export_working_state_to_ind(ind);
}

void LeaderMigrating::moderate_perturb(Individual *ind) {
    load_individual(ind);

    const int target_changed_routes = std::min(
        5,
        std::max(2, static_cast<int>(std::ceil(0.25 * static_cast<double>(num_routes))))
    );
    last_moderate_target_changed_routes = target_changed_routes;
    last_moderate_changed_routes = 0;
    last_moderate_attempt_count = 0;

    moderate_perturb_changed_routes = 0;
    constexpr int max_attempt_count = 200;

    int attempt_count = 0;

    while (moderate_perturb_changed_routes < target_changed_routes && attempt_count < max_attempt_count) {
        attempt_count++;

        const int op = perturb_moderate_op_selector(random_engine);
        const bool has_moved = (this->*perturb_moderate_ops[op])();

        if (!has_moved) {
            continue;
        }

        moderate_perturb_changed_routes += 2;
    }
    last_moderate_changed_routes = moderate_perturb_changed_routes;
    last_moderate_attempt_count = attempt_count;

    export_individual(ind);
}

void LeaderMigrating::strong_perturb(Individual *ind) {
    load_ind_to_working_state(ind);

    const int target_changed_routes = std::ceil(1.2 * std::sqrt(w_num_routes));
    const int max_attempt_count = 8 + 4 * target_changed_routes;
    last_strong_target_changed_routes = target_changed_routes;
    last_strong_changed_routes = 0;
    last_strong_attempt_count = 0;

    reset_working_touched_routes();

    int attempt_count = 0;
    int num_touched_routes = 0;
    while (num_touched_routes < target_changed_routes && attempt_count < max_attempt_count) {
        attempt_count++;

        const int op = perturb_op_selector(random_engine);
        (void)(this->*perturb_ops_no_cost[op])();

        num_touched_routes = count_working_touched_routes();
    }
    last_strong_changed_routes = num_touched_routes;
    last_strong_attempt_count = attempt_count;

    (void)op_relocate_inter_empty_no_cost();
    (void)op_relocate2_inter_empty_no_cost();
    (void)op_relocate3_inter_empty_no_cost();

    w_upper_cost = instance->calculate_total_dist_follower(w_routes, w_num_routes, w_num_nodes_per_route);
    instance->evals_ += (instance->num_customer_ + w_num_routes) / static_cast<double>(instance->problem_size_);

    export_working_state_to_ind(ind);
}

void LeaderMigrating::reset_working_touched_routes() {
    if (w_touched_route.size() != static_cast<size_t>(route_cap)) {
        w_touched_route.assign(static_cast<size_t>(route_cap), 0);
    } else {
        std::fill(w_touched_route.begin(), w_touched_route.end(), 0);
    }
}

bool LeaderMigrating::mark_working_route_touched(const int route) {
    if (route < 0 || route >= route_cap) return false;

    int& touched = w_touched_route[static_cast<size_t>(route)];
    const bool is_new = touched == 0;
    touched = 1;
    return is_new;
}

int LeaderMigrating::count_working_touched_routes() const {
    return static_cast<int>(std::count(w_touched_route.begin(), w_touched_route.end(), 1));
}

void LeaderMigrating::load_ind_to_working_state(const Individual* ind) {
    this->w_num_routes = ind->num_routes;
    for (int i = 0; i < w_num_routes; ++i) {
        memcpy(this->w_routes[i], ind->routes[i], sizeof(int) * node_cap);
    }
    memcpy(this->w_num_nodes_per_route, ind->num_nodes_per_route, sizeof(int) * route_cap);
    memcpy(this->w_demand_sum_per_route, ind->demand_sum_per_route, sizeof(int) * route_cap);
    this->w_upper_cost = ind->upper_cost;
}

void LeaderMigrating::export_working_state_to_ind(Individual* ind) const {
    ind->num_routes = this->w_num_routes;
    for (int i = 0; i < w_num_routes; ++i) {
        memcpy(ind->routes[i], this->w_routes[i], sizeof(int) * node_cap);
    }
    memcpy(ind->num_nodes_per_route, this->w_num_nodes_per_route, sizeof(int) * route_cap);
    memcpy(ind->demand_sum_per_route, this->w_demand_sum_per_route, sizeof(int) * route_cap);
    ind->upper_cost = this->w_upper_cost;
}

bool LeaderMigrating::op_relocate_intra_no_cost() {
    return perform_intra_move_no_cost(&LeaderMigrating::node_relocate_intra_direct); // M1
}
bool LeaderMigrating::op_relocate_inter_no_cost() {
    return perform_inter_move_no_cost(&LeaderMigrating::node_relocate_inter_direct); // M2
}
bool LeaderMigrating::op_swap_intra_no_cost() {
    return perform_intra_move_no_cost(&LeaderMigrating::node_swap_intra_direct); // M3
}
bool LeaderMigrating::op_swap_inter_no_cost() {
    return perform_inter_move_no_cost(&LeaderMigrating::node_swap_inter_direct); // M4
}
bool LeaderMigrating::op_2opt_intra_no_cost() {
    return perform_intra_move_no_cost(&LeaderMigrating::two_opt_intra_direct); // M5
}
bool LeaderMigrating::op_2opt_inter_h2h_no_cost() {
    return perform_inter_move_no_cost(&LeaderMigrating::two_opt_inter_head_to_head_direct); // M6
}
bool LeaderMigrating::op_2opt_inter_h2t_no_cost() {
    return perform_inter_move_no_cost(&LeaderMigrating::two_opt_inter_head_to_tail_direct); // M7
}
bool LeaderMigrating::op_relocate_inter_empty_no_cost() {
    return perform_inter_move_with_empty_route_no_cost(&LeaderMigrating::node_relocate_inter_with_empty_route_direct); // M8
}

bool LeaderMigrating::op_relocate2_inter_empty_no_cost() {
    return perform_inter_move_with_empty_route_no_cost(&LeaderMigrating::node_relocate2_inter_with_empty_route_direct); // M8
}

bool LeaderMigrating::op_relocate3_inter_empty_no_cost() {
    return perform_inter_move_with_empty_route_no_cost(&LeaderMigrating::node_relocate3_inter_with_empty_route_direct); // M8
}

bool LeaderMigrating::perform_intra_move_no_cost(const IntraMemNoCostFn fn) {
    if (w_num_routes < 1) return false;

    dist_route.param(Param(0, w_num_routes - 1));
    const int r = dist_route(random_engine);

    const bool is_moved = (this->*fn)(w_routes[r], w_num_nodes_per_route[r]);
    if (is_moved) {
        mark_working_route_touched(r);
    }

    return is_moved;
}

bool LeaderMigrating::perform_inter_move_no_cost(const InterMemNoCostFn fn) {
    if (w_num_routes <= 1) return false;

    dist_route.param(Param(0, w_num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    const bool is_moved = (this->*fn)(w_routes[r1], w_routes[r2],
        w_num_nodes_per_route[r1], w_num_nodes_per_route[r2],
        w_demand_sum_per_route[r1], w_demand_sum_per_route[r2]);

    if (is_moved) {
        mark_working_route_touched(r1);
        mark_working_route_touched(r2);

        // Clean empty routes if any, and maintain the route contiguity in the working memory arrays
        auto remove_if_empty = [&](const int route) {
            if (w_demand_sum_per_route[route] == 0 && w_num_routes > 0) {
                const int last = w_num_routes - 1;
                mark_working_route_touched(last);

                std::swap(w_routes[route], w_routes[last]);
                std::swap(w_demand_sum_per_route[route], w_demand_sum_per_route[last]);
                std::swap(w_num_nodes_per_route[route], w_num_nodes_per_route[last]);
                std::memset(w_routes[last], 0, sizeof(int) * node_cap);

                w_num_nodes_per_route[last] = 0;
                w_demand_sum_per_route[last] = 0;

                w_num_routes--;
            }
        };

        if (w_demand_sum_per_route[r1] == 0 || w_demand_sum_per_route[r2] == 0) {
            const int empty_r = w_demand_sum_per_route[r1] == 0 ? r1 : r2;
            remove_if_empty(empty_r);
        }

        std::fill(w_num_nodes_per_route + w_num_routes, w_num_nodes_per_route + route_cap, 0);
        std::fill(w_demand_sum_per_route + w_num_routes, w_demand_sum_per_route + route_cap, 0);
    }

    return is_moved;
}

bool LeaderMigrating::perform_inter_move_with_empty_route_no_cost(const InterMemNoCostFn fn) {
    if (w_num_routes < 1 || w_num_routes >= route_cap) return false;

    dist_route.param(Param(0, w_num_routes - 1));
    const int r1 = dist_route(random_engine);
    const int r2 = w_num_routes;

    std::memset(w_routes[r2], 0, sizeof(int) * node_cap);
    w_num_nodes_per_route[r2] = 0;
    w_demand_sum_per_route[r2] = 0;

    const bool is_moved = (this->*fn)(w_routes[r1], w_routes[r2],
        w_num_nodes_per_route[r1],w_num_nodes_per_route[r2],
        w_demand_sum_per_route[r1], w_demand_sum_per_route[r2]);

    if (is_moved) {
        w_num_routes++;
        mark_working_route_touched(r1);
        mark_working_route_touched(r2);
    }

    return is_moved;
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
    if (length1 < 4) return false;

    const int depot = instance->depot_;

    route2[0] = depot;
    route2[1] = depot;
    length2 = 2;
    loading2 = 0;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];

    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);

    route2[1] = x;
    route2[2] = depot;
    length2 = 3;
    loading2 += instance->get_customer_demand_(x);

    return true;
}

bool LeaderMigrating::node_relocate2_inter_with_empty_route_direct(
    int *route1, int *route2,
    int &length1, int &length2,
    int &loading1, int &loading2) {

    if (length1 < 5) return false; // need at least depot + 2 nodes + depot

    const int depot = instance->depot_;

    // initialize empty route2
    route2[0] = depot;
    route2[1] = depot;
    length2 = 2;
    loading2 = 0;

    // pick starting index (ensure i+1 valid customer)
    dist_i.param(Param(1, length1 - 3));
    const int i = dist_i(random_engine);

    const int x1 = route1[i];
    const int x2 = route1[i + 1];

    // remove segment [i, i+1] from route1
    for (int p = i; p < length1 - 2; p++) {
        route1[p] = route1[p + 2];
    }
    length1 -= 2;

    const int demand = instance->get_customer_demand_(x1)
                     + instance->get_customer_demand_(x2);
    loading1 -= demand;

    // insert into route2: depot - x1 - x2 - depot
    route2[1] = x1;
    route2[2] = x2;
    route2[3] = depot;
    length2 = 4;
    loading2 += demand;

    return true;
}

bool LeaderMigrating::node_relocate3_inter_with_empty_route_direct(
    int *route1, int *route2,
    int &length1, int &length2,
    int &loading1, int &loading2) {

    if (length1 < 6) return false; // depot + 3 nodes + depot

    const int depot = instance->depot_;

    // initialize empty route2
    route2[0] = depot;
    route2[1] = depot;
    length2 = 2;
    loading2 = 0;

    // pick starting index (ensure i+2 valid)
    dist_i.param(Param(1, length1 - 4));
    const int i = dist_i(random_engine);

    const int x1 = route1[i];
    const int x2 = route1[i + 1];
    const int x3 = route1[i + 2];

    // remove segment [i, i+1, i+2]
    for (int p = i; p < length1 - 3; p++) {
        route1[p] = route1[p + 3];
    }
    length1 -= 3;

    const int demand = instance->get_customer_demand_(x1)
                     + instance->get_customer_demand_(x2)
                     + instance->get_customer_demand_(x3);
    loading1 -= demand;

    // insert into route2
    route2[1] = x1;
    route2[2] = x2;
    route2[3] = x3;
    route2[4] = depot;
    length2 = 5;
    loading2 += demand;

    return true;
}

void LeaderMigrating::light_perturb(Individual *ind) {
    load_individual(ind);

    const int target_changed_routes = std::min(
        2,
        std::max(1, static_cast<int>(std::ceil(0.15 * static_cast<double>(num_routes))))
    );
    last_light_target_changed_routes = target_changed_routes;
    last_light_changed_routes = 0;
    last_light_attempt_count = 0;

    light_perturb_changed_routes = 0;
    constexpr int max_attempt_count = 100;

    int attempt_count = 0;

    while (light_perturb_changed_routes < target_changed_routes && attempt_count < max_attempt_count) {
        attempt_count++;

        const int op = perturb_light_op_selector(random_engine);
        const bool has_moved = (this->*perturb_light_ops[op])();

        if (!has_moved) {
            continue;
        }

        light_perturb_changed_routes += (op == 1 || op == 3) ? 2 : 1;
    }
    last_light_changed_routes = light_perturb_changed_routes;
    last_light_attempt_count = attempt_count;

    export_individual(ind);
}

bool LeaderMigrating::op_relocate_intra_light() {
    return perform_intra_move_light(&LeaderMigrating::node_relocate_intra_light);
}

bool LeaderMigrating::op_relocate_inter_light() {
    return perform_inter_move_light(&LeaderMigrating::node_relocate_inter_light);
}

bool LeaderMigrating::op_swap_intra_light() {
    return perform_intra_move_light(&LeaderMigrating::node_swap_intra_light);
}

bool LeaderMigrating::op_swap_inter_light() {
    return perform_inter_move_light(&LeaderMigrating::node_swap_inter_light);
}

bool LeaderMigrating::op_2opt_intra_light() {
    return perform_intra_move_light(&LeaderMigrating::two_opt_intra_light);
}

bool LeaderMigrating::op_2opt_inter_h2h_light() {
    return perform_inter_move_light(&LeaderMigrating::two_opt_inter_head_to_head_light);
}

bool LeaderMigrating::op_2opt_inter_h2t_light() {
    return perform_inter_move_light(&LeaderMigrating::two_opt_inter_head_to_tail_light);
}

bool LeaderMigrating::op_relocate_inter_with_empty_route_light() {
    return perform_inter_move_with_empty_route_light(&LeaderMigrating::node_relocate_inter_with_empty_route_light);
}

bool LeaderMigrating::perform_intra_move_light(IntraMemNoCostFn fn) {
    if (num_routes < 1) return false;

    dist_route.param(Param(0, num_routes - 1));
    const int r = dist_route(random_engine);

    return (this->*fn)(routes[r], num_nodes_per_route[r]);
}

bool LeaderMigrating::perform_inter_move_light(InterMemNoCostFn fn) {
    if (num_routes <= 1) return false;

    bool is_moved = false;

    dist_route.param(Param(0, num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    is_moved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
                        demand_sum_per_route[r1], demand_sum_per_route[r2]);

    if (is_moved) {
        clean_empty_routes(r1, r2);
    }

    return is_moved;
}

bool LeaderMigrating::perform_inter_move_with_empty_route_light(InterMemNoCostFn fn) {
    if (num_routes < 1) return false;

    bool is_moved = false;

    dist_route.param(Param(0, num_routes - 1));
    const int r1 = dist_route(random_engine);
    const int r2 = num_routes;

    is_moved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
            demand_sum_per_route[r1], demand_sum_per_route[r2]);

    if (is_moved) num_routes++;

    return is_moved;
}

bool LeaderMigrating::node_relocate_intra_light(int *route, int length) {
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
    upper_cost += change;

    return true;
}

bool LeaderMigrating::node_swap_intra_light(int *route, int length) {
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
    upper_cost += change;

    return true;
}

bool LeaderMigrating::two_opt_intra_light(int *route, int length) {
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
    upper_cost += change;

    return true;
}

bool LeaderMigrating::node_relocate_inter_light(int *route1, int *route2, int &length1, int &length2, int &loading1,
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
    upper_cost += change;

    return true;
}

bool LeaderMigrating::node_swap_inter_light(int *route1, int *route2, int &length1, int &length2, int &loading1,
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
    upper_cost += change;

    return true;
}

bool LeaderMigrating::two_opt_inter_head_to_head_light(int *route1, int *route2, int &length1, int &length2,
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

    upper_cost += change;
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

bool LeaderMigrating::two_opt_inter_head_to_tail_light(int *route1, int *route2, int &length1, int &length2,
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

    upper_cost += change;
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

bool LeaderMigrating::node_relocate_inter_with_empty_route_light(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 4 || length2 != 0) return false;

    const int depot = instance->depot_;
    route2[0] = depot;
    route2[1] = depot;
    length2 = 2;
    loading2 = 0;

    bool has_moved = false;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];

    const double original_cost = instance->get_distance(route1[i - 1], x) +
                                 instance->get_distance(x, route1[i + 1]);
    const double modified_cost = instance->get_distance(route1[i - 1], route1[i + 1]) +
                                 instance->get_distance(route2[0], x) +
                                 instance->get_distance(x, route2[1]);

    const double change = modified_cost - original_cost;

    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);

    route2[1] = x;
    route2[2] = depot;
    length2 = 3;
    loading2 += instance->get_customer_demand_(x);
    upper_cost += change;

    has_moved = true;

    return has_moved;
}
