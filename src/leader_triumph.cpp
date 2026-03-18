//
// Created by Codex on 18/03/2026.
//

#include "leader_triumph.hpp"

#include <algorithm>
#include <cstring>
#include <iomanip>

LeaderTriumph::LeaderTriumph(std::mt19937& engine, Case* instance, Preprocessor* preprocessor)
    : Leader(engine, instance, preprocessor),
      exploit_(engine, instance, preprocessor),
      perturb_candidate_(std::make_unique<Individual>(instance, preprocessor)),
      op_selector(0, kNumOps - 1) {
    max_attempts = preprocessor->params.max_attempts;
    max_chain_len = preprocessor->params.max_chain_length;

    ops_no_cost = {
        &LeaderTriumph::op_relocate_intra_no_cost,
        &LeaderTriumph::op_relocate_inter_no_cost,
        &LeaderTriumph::op_swap_intra_no_cost,
        &LeaderTriumph::op_swap_inter_no_cost,
        &LeaderTriumph::op_2opt_intra_no_cost,
        &LeaderTriumph::op_2opt_inter_h2h_no_cost,
        &LeaderTriumph::op_2opt_inter_h2t_no_cost,
        &LeaderTriumph::op_relocate_inter_empty_no_cost
    };
}

bool LeaderTriumph::neighbourhood_explore(Individual* ind, const double& history_val) {
    return exploit_.neighbourhood_explore(ind, history_val);
}

bool LeaderTriumph::macro_perturb(Individual* ind, const double& history_val, int strength_level) {
    ++macro_calls_;

    const double preserved_lower_cost = ind->lower_cost;
    *perturb_candidate_ = *ind;

    load_individual(perturb_candidate_.get());

    const int chain_length = compute_macro_chain_length(strength_level, num_routes);
    bool has_any_moved = false;
    for (int step = 0; step < chain_length; ++step) {
        const int op = op_selector(random_engine);
        if ((this->*ops_no_cost[op])()) {
            has_any_moved = true;
        }
    }

    if (!has_any_moved) {
        return false;
    }

    upper_cost = instance->calculate_total_dist_follower(routes, num_routes, num_nodes_per_route);
    instance->evals_ += (instance->num_customer_ + num_routes) / static_cast<double>(instance->problem_size_);
    export_individual(perturb_candidate_.get());

    const int repair_steps = compute_short_repair_steps(chain_length);
    int consecutive_failures = 0;
    for (int step = 0; step < repair_steps; ++step) {
        const bool improved = exploit_.neighbourhood_explore(perturb_candidate_.get(), perturb_candidate_->upper_cost);
        if (improved) {
            consecutive_failures = 0;
        } else {
            ++consecutive_failures;
            if (consecutive_failures >= 4) {
                break;
            }
        }
    }

    history_cost = history_val;
    upper_cost = ind->upper_cost;
    const double change = perturb_candidate_->upper_cost - ind->upper_cost;
    if (!accept(AcceptRule::Late, change)) {
        return false;
    }

    commit_candidate_upper_state(perturb_candidate_.get(), ind);
    ind->lower_cost = preserved_lower_cost;
    ++macro_accepts_;
    return true;
}

void LeaderTriumph::write_operator_profile(std::ostream& os) const {
    exploit_.write_operator_profile(os);
    os << "\nleader_triumph_macro_profile\n";
    os << "macro_calls=" << macro_calls_ << "\n";
    os << "macro_accepts=" << macro_accepts_ << "\n";
    const double accept_rate = macro_calls_ > 0 ? (100.0 * static_cast<double>(macro_accepts_) / static_cast<double>(macro_calls_)) : 0.0;
    os << "macro_accept_rate(%)=" << std::fixed << std::setprecision(3) << accept_rate << "\n";
}

bool LeaderTriumph::op_relocate_intra_no_cost() {
    return perform_intra_move_no_cost(&LeaderTriumph::node_relocate_intra_direct);
}

bool LeaderTriumph::op_relocate_inter_no_cost() {
    return perform_inter_move_no_cost(&LeaderTriumph::node_relocate_inter_direct);
}

bool LeaderTriumph::op_swap_intra_no_cost() {
    return perform_intra_move_no_cost(&LeaderTriumph::node_swap_intra_direct);
}

bool LeaderTriumph::op_swap_inter_no_cost() {
    return perform_inter_move_no_cost(&LeaderTriumph::node_swap_inter_direct);
}

bool LeaderTriumph::op_2opt_intra_no_cost() {
    return perform_intra_move_no_cost(&LeaderTriumph::two_opt_intra_direct);
}

bool LeaderTriumph::op_2opt_inter_h2h_no_cost() {
    return perform_inter_move_no_cost(&LeaderTriumph::two_opt_inter_head_to_head_direct);
}

bool LeaderTriumph::op_2opt_inter_h2t_no_cost() {
    return perform_inter_move_no_cost(&LeaderTriumph::two_opt_inter_head_to_tail_direct);
}

bool LeaderTriumph::op_relocate_inter_empty_no_cost() {
    return perform_inter_move_with_empty_route_no_cost(&LeaderTriumph::node_relocate_inter_with_empty_route_direct);
}

bool LeaderTriumph::perform_intra_move_no_cost(const NoCostIntraMemFn fn) {
    if (num_routes < 1) return false;

    dist_route.param(Param(0, num_routes - 1));
    const int r = dist_route(random_engine);
    return (this->*fn)(routes[r], num_nodes_per_route[r]);
}

bool LeaderTriumph::perform_inter_move_no_cost(const NoCostInterMemFn fn) {
    if (num_routes <= 1) return false;

    dist_route.param(Param(0, num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    const bool moved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
        demand_sum_per_route[r1], demand_sum_per_route[r2]);
    if (moved) {
        clean_empty_routes(r1, r2);
    }

    return moved;
}

bool LeaderTriumph::perform_inter_move_with_empty_route_no_cost(const NoCostInterMemFn fn) {
    if (num_routes < 1 || num_routes >= route_cap) return false;

    dist_route.param(Param(0, num_routes - 1));
    const int r1 = dist_route(random_engine);
    const int r2 = num_routes;

    std::memset(routes[r2], 0, sizeof(int) * node_cap);
    num_nodes_per_route[r2] = 0;
    demand_sum_per_route[r2] = 0;

    const bool moved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
        demand_sum_per_route[r1], demand_sum_per_route[r2]);
    if (moved) {
        ++num_routes;
    }

    return moved;
}

void LeaderTriumph::clean_empty_routes(const int r1, const int r2) {
    auto remove_if_empty = [&](const int route) {
        if (demand_sum_per_route[route] == 0 && num_routes > 0) {
            const int last = num_routes - 1;
            std::swap(routes[route], routes[last]);
            std::swap(demand_sum_per_route[route], demand_sum_per_route[last]);
            std::swap(num_nodes_per_route[route], num_nodes_per_route[last]);
            std::memset(routes[last], 0, sizeof(int) * node_cap);
            num_nodes_per_route[last] = 0;
            demand_sum_per_route[last] = 0;
            --num_routes;
        }
    };

    if (demand_sum_per_route[r1] == 0 || demand_sum_per_route[r2] == 0) {
        remove_if_empty(demand_sum_per_route[r1] == 0 ? r1 : r2);
    }

    std::fill(num_nodes_per_route + num_routes, num_nodes_per_route + route_cap, 0);
    std::fill(demand_sum_per_route + num_routes, demand_sum_per_route + route_cap, 0);
}

bool LeaderTriumph::node_relocate_intra_direct(int* route, int length) {
    if (length <= 4) return false;

    dist_i.param(Param(1, length - 2));
    const int i = dist_i(random_engine);
    dist_j.param(Param(1, length - 3));
    const int t = dist_j(random_engine);
    const int j = (t >= i) ? (t + 1) : t;

    relocate_pos(route, i, j);
    return true;
}

bool LeaderTriumph::node_relocate_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2) {
    if (length1 < 3 || length2 < 3) return false;

    int feasible_count = 0;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            ++feasible_count;
        }
    }
    if (feasible_count == 0) return false;

    dist_i.param(Param(0, feasible_count - 1));
    int pick = dist_i(random_engine);

    int chosen_i = -1;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            if (pick-- == 0) {
                chosen_i = i;
                break;
            }
        }
    }

    if (chosen_i < 0) return false;

    dist_j.param(Param(0, length2 - 2));
    const int j = dist_j(random_engine);
    const int x = route1[chosen_i];

    for (int p = chosen_i; p < length1 - 1; ++p) {
        route1[p] = route1[p + 1];
    }
    --length1;
    loading1 -= instance->get_customer_demand_(x);

    for (int q = length2; q > j + 1; --q) {
        route2[q] = route2[q - 1];
    }
    route2[j + 1] = x;
    ++length2;
    loading2 += instance->get_customer_demand_(x);

    return true;
}

bool LeaderTriumph::node_swap_intra_direct(int* route, int length) {
    if (length < 6) return false;

    dist_i.param(Param(1, length - 4));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 2, length - 2));
    const int j = dist_j(random_engine);

    std::swap(route[i], route[j]);
    return true;
}

bool LeaderTriumph::node_swap_inter_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2) {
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

    const int demand_i = instance->get_customer_demand_(route1[chosen_i]);
    const int demand_j = instance->get_customer_demand_(route2[chosen_j]);

    std::swap(route1[chosen_i], route2[chosen_j]);
    loading1 = loading1 - demand_i + demand_j;
    loading2 = loading2 - demand_j + demand_i;
    return true;
}

bool LeaderTriumph::two_opt_intra_direct(int* route, int length) {
    if (length < 5) return false;

    dist_i.param(Param(1, length - 3));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 1, length - 2));
    const int j = dist_j(random_engine);

    std::reverse(route + i, route + j + 1);
    return true;
}

bool LeaderTriumph::two_opt_inter_head_to_head_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2) {
    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; ++i) {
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
    for (int i = n2; i >= 0; --i) {
        route1[counter1++] = route2[i];
    }

    int counter2 = 0;
    for (int i = length1 - 1; i >= n1 + 1; --i) {
        temp_r2[counter2++] = temp_r1[i];
    }
    for (int i = n2 + 1; i < length2; ++i) {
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

bool LeaderTriumph::two_opt_inter_head_to_tail_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2) {
    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; ++i) {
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
    for (int i = n2 + 1; i < length2; ++i) {
        route1[counter1++] = route2[i];
    }

    int counter2 = n2 + 1;
    for (int i = n1 + 1; i < length1; ++i) {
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

bool LeaderTriumph::node_relocate_inter_with_empty_route_direct(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2) {
    if (length1 < 4 || length2 != 0) return false;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];

    for (int p = i; p < length1 - 1; ++p) {
        route1[p] = route1[p + 1];
    }
    --length1;
    loading1 -= instance->get_customer_demand_(x);

    route2[1] = x;
    length2 = 3;
    loading2 += instance->get_customer_demand_(x);
    return true;
}

int LeaderTriumph::compute_macro_chain_length(const int strength_level, const int route_count) const {
    const int clamped_level = std::clamp(strength_level, 0, static_cast<int>(kMacroMultipliers.size()) - 1);
    const int edge_count = instance->num_customer_ + route_count;
    const int base = std::max(1, (edge_count + kWorstCostDistanceCallsPerMove - 1) / kWorstCostDistanceCallsPerMove);
    const int chain_len = kMacroMultipliers[clamped_level] * base;
    return std::min(std::max(chain_len, 24), std::max(1, max_chain_len));
}

int LeaderTriumph::compute_short_repair_steps(const int chain_length) const {
    return std::clamp(chain_length / 4, 4, std::max(4, max_attempts));
}

void LeaderTriumph::commit_candidate_upper_state(const Individual* src, Individual* dst) const {
    dst->num_routes = src->num_routes;
    dst->upper_cost = src->upper_cost;
    std::memcpy(dst->num_nodes_per_route, src->num_nodes_per_route, sizeof(int) * route_cap);
    std::memcpy(dst->demand_sum_per_route, src->demand_sum_per_route, sizeof(int) * route_cap);
    for (int r = 0; r < route_cap; ++r) {
        std::memcpy(dst->routes[r], src->routes[r], sizeof(int) * node_cap);
    }
}
