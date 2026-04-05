//
// Created by Yinghao Qin on 22/01/2026.
//

#include "leader.hpp"


Leader::Leader(std::mt19937& engine, Case *instance, Preprocessor *preprocessor)
    : instance(instance),
      preprocessor(preprocessor),
      random_engine(engine) {
    this->route_cap = preprocessor->route_cap_;
    this->node_cap  = preprocessor->node_cap_;

    prepare_temp_buffers(node_cap);

    prepare_greedy_moves();
    std::iota(greedy_move_indices.begin(), greedy_move_indices.end(), 0);

    // ---- reserve for route_pairs (do once) ----
    route_pairs.max_load_factor(0.7f);

    // upper-bound number of pairs ~ num_routes*(num_routes-1)/2
    // use route_cap as conservative bound, but cap it to avoid huge memory
    const size_t cap_routes = static_cast<size_t>(std::min(route_cap, 512)); // 512 or 1024 as a safe cap
    const size_t expected_pairs = cap_routes * (cap_routes - 1) / 2;

    route_pairs.reserve(expected_pairs);
}

Leader::~Leader() noexcept {
    delete[] temp_r1; temp_r1 = nullptr;
    delete[] temp_r2; temp_r2 = nullptr;
}

void Leader::load_individual(const Individual* ind) {
    this->upper_cost = ind->upper_cost;
    this->num_routes = ind->num_routes;

    this->routes = ind->routes;
    this->num_nodes_per_route = ind->num_nodes_per_route;
    this->demand_sum_per_route = ind->demand_sum_per_route;

    on_after_load(ind);   // hook
}

void Leader::export_individual(Individual* ind) const {
    ind->upper_cost = this->upper_cost;
    ind->num_routes = this->num_routes;
}

void Leader::greedy_descent(Individual *ind) {
    load_individual(ind);

    bool improvement_found = true;
    int loop_count = 0;

    while (improvement_found) {
        std::shuffle(greedy_move_indices.begin(), greedy_move_indices.end(), random_engine);

        improvement_found = false;

        for (const int choice : greedy_move_indices) {
            bool move_succeeded = false;

            if (choice < kNumIntraGreedy) {
                move_succeeded = perform_intra_move_greedy(intra_greedy_moves[choice]);
            } else {
                const int inter_idx = choice - kNumIntraGreedy;
                if (inter_idx < kNumInterGreedy) {
                    move_succeeded = perform_inter_move_greedy(inter_greedy_moves[inter_idx]);
                } else {
                    std::cerr << "Invalid greedy move index: " << inter_idx << '\n';
                    std::exit(1);
                }
            }

            if (move_succeeded) {
                improvement_found = true;
            }
        }

        ++loop_count;
    }

    export_individual(ind);
}

void Leader::light_repair(Individual *ind) {
    load_individual(ind);

    perform_intra_move_single_pass(&Leader::move7_intra_impro);
    perform_inter_move_single_pass(&Leader::move8_inter_impro);
    perform_intra_move_single_pass(&Leader::move7_intra_impro);

    export_individual(ind);
}

void Leader::moderate_repair(Individual *ind) {
    load_individual(ind);

    perform_intra_move_greedy(&Leader::move7_intra_impro);
    perform_inter_move_greedy(&Leader::move1_inter_impro);
    perform_inter_move_greedy(&Leader::move8_inter_impro);
    perform_intra_move_greedy(&Leader::move7_intra_impro);

    export_individual(ind);
}

void Leader::prepare_greedy_moves() {
    intra_greedy_moves = {
        &Leader::move1_intra_impro,
        &Leader::move2_intra_impro,
        &Leader::move3_intra_impro,
        &Leader::move4_intra_impro,
        &Leader::move5_intra_impro,
        &Leader::move6_intra_impro,
        &Leader::move7_intra_impro
    };

    inter_greedy_moves = {
        &Leader::move1_inter_impro,
        &Leader::move2_inter_impro,
        &Leader::move3_inter_impro,
        &Leader::move4_inter_impro,
        &Leader::move5_inter_impro,
        &Leader::move6_inter_impro,
        &Leader::move8_inter_impro,
        &Leader::move9_inter_impro
    };
}

void Leader::prepare_temp_buffers(const int required_size) {
    if (temp_buffer_size >= required_size) return;

    delete[] temp_r1;
    delete[] temp_r2;

    temp_r1 = new int[required_size];
    temp_r2 = new int[required_size];
    temp_buffer_size = required_size;
}

bool Leader::perform_intra_move_greedy(const IntraGreedyMemFn fn) {
    if (num_routes < 1) return false;

    bool is_successful = false;

    for (int i = 0; i < num_routes; ++i) {
        bool is_improved;
        do {
            is_improved = (this->*fn)(routes[i], num_nodes_per_route[i], AcceptRule::Greedy);
            is_successful = is_improved || is_successful;
        } while (is_improved);
    }

    return is_successful;
}

bool Leader::perform_inter_move_greedy(const InterGreedyMemFn fn) {
    if (num_routes <= 1) return false;

    bool is_successful = false;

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

    route_pairs.clear();
    for (int i = 0; i < num_routes - 1; i++) {
        for (int j = i + 1; j < num_routes; j++) {
            route_pairs.insert(make_pair(i, j));
        }
    }

    while (!route_pairs.empty()) {
        auto [r1, r2] = *route_pairs.begin();
        route_pairs.erase(route_pairs.begin());

        bool is_improved;
        do {
            is_improved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
                                    demand_sum_per_route[r1], demand_sum_per_route[r2],  AcceptRule::Greedy);
            is_successful = is_improved || is_successful;

            if (is_improved) {
                // clean the route beyond the length
                std::fill(routes[r1] + num_nodes_per_route[r1], routes[r1] + node_cap, 0);
                std::fill(routes[r2] + num_nodes_per_route[r2], routes[r2] + node_cap, 0);

                if (demand_sum_per_route[r1] == 0 || demand_sum_per_route[r2] == 0) {
                    const int empty_r = demand_sum_per_route[r1] == 0 ? r1 : r2;
                    remove_if_empty(empty_r);
                    for (int i = 0; i < num_routes; i++) {
                        route_pairs.erase({i, num_routes});
                    }

                    if (r1 <= num_routes - 1) {
                        for (int i = 0; i < r1; i++) {
                            route_pairs.emplace(i, r1);
                        }
                    }
                    if (r2 <= num_routes - 1) {
                        for (int i = 0; i < r2; i++) {
                            route_pairs.emplace(i, r2);
                        }
                    }

                    // Clear unused routes beyond num_routes
                    std::fill(num_nodes_per_route + num_routes, num_nodes_per_route + route_cap, 0);
                    std::fill(demand_sum_per_route + num_routes, demand_sum_per_route + route_cap, 0);

                    break;
                }
            }
        } while (is_improved);

    }

    return is_successful;
}

bool Leader::perform_intra_move_single_pass(const IntraGreedyMemFn fn) {
    if (num_routes < 1) return false;

    bool is_successful = false;

    for (int i = 0; i < num_routes; ++i) {
        const bool is_improved = (this->*fn)(routes[i], num_nodes_per_route[i], AcceptRule::Greedy);
        is_successful = is_improved || is_successful;
    }

    return is_successful;
}

bool Leader::perform_inter_move_single_pass(const InterGreedyMemFn fn) {
    if (num_routes <= 1) return false;

    bool is_successful = false;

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

    route_pairs.clear();
    for (int i = 0; i < num_routes - 1; i++) {
        for (int j = i + 1; j < num_routes; j++) {
            route_pairs.insert(make_pair(i, j));
        }
    }

    while (!route_pairs.empty()) {
        auto [r1, r2] = *route_pairs.begin();
        route_pairs.erase(route_pairs.begin());

        if (r1 >= num_routes || r2 >= num_routes || r1 == r2) continue;

        bool is_improved = (this->*fn)(routes[r1], routes[r2], num_nodes_per_route[r1], num_nodes_per_route[r2],
                                       demand_sum_per_route[r1], demand_sum_per_route[r2], AcceptRule::Greedy);
        is_successful = is_improved || is_successful;

        if (is_improved) {
            // clean the route beyond the length
            std::fill(routes[r1] + num_nodes_per_route[r1], routes[r1] + node_cap, 0);
            std::fill(routes[r2] + num_nodes_per_route[r2], routes[r2] + node_cap, 0);

            if (demand_sum_per_route[r1] == 0 || demand_sum_per_route[r2] == 0) {
                const int empty_r = demand_sum_per_route[r1] == 0 ? r1 : r2;
                remove_if_empty(empty_r);
                for (int i = 0; i < num_routes; i++) {
                    route_pairs.erase({i, num_routes});
                }

                if (r1 <= num_routes - 1) {
                    for (int i = 0; i < r1; i++) {
                        route_pairs.emplace(i, r1);
                    }
                }
                if (r2 <= num_routes - 1) {
                    for (int i = 0; i < r2; i++) {
                        route_pairs.emplace(i, r2);
                    }
                }

                // Clear unused routes beyond num_routes
                std::fill(num_nodes_per_route + num_routes, num_nodes_per_route + route_cap, 0);
                std::fill(demand_sum_per_route + num_routes, demand_sum_per_route + route_cap, 0);

                break;
            }
        }
    }

    return is_successful;
}

void Leader::relocate_pos(int* route, const int from, const int to) {
    if (from == to) return;

    const int x = route[from];

    if (from < to) {
        for (int i = from; i < to; ++i)
            route[i] = route[i + 1];
    } else { // a > b
        for (int i = from; i > to; --i)
            route[i] = route[i - 1];
    }

    route[to] = x;
}

bool Leader::move1_intra_impro(int* route, const int length, AcceptRule rule) {
    if (length <= 4) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 1; ++i) {
        for (int j = 1; j < length - 1; ++j) {
            if (i == j) continue;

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

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                relocate_pos(route, i, j);
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }
    end_loops:;

    return has_moved;
}

bool Leader::move1_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2,
    AcceptRule rule) {
    if (length1 < 3 || length2 < 3) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) > instance->max_vehicle_capa_) {
            continue;
        }
        for (int j = 0; j < length2 - 1; ++j) {
            original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                            instance->get_distance(route1[i], route1[i + 1]) +
                            instance->get_distance(route2[j], route2[j + 1]);
            modified_cost = instance->get_distance(route1[i - 1], route1[i + 1]) +
                            instance->get_distance(route2[j], route1[i]) +
                            instance->get_distance(route1[i], route2[j + 1]);

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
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

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move2_intra_impro(int *route, const int length, AcceptRule rule) {
    if (length <= 4) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 2; ++i) {
        for (int j = 0; j < length - 1; j++) {
            if (j == i - 1 || j == i || j == i + 1) continue;

            if (i < j) {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[i + 2]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[i - 1], route[i + 2]) +
                                instance->get_distance(route[j], route[i]) +
                                instance->get_distance(route[i + 1], route[j + 1]);
            } else {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[i + 2]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[j], route[i]) +
                                instance->get_distance(route[i + 1], route[j + 1]) +
                                instance->get_distance(route[i - 1], route[i + 2]);
            }

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                const int u = route[i];
                const int x = route[i + 1];
                if (i < j) {
                    for (int k = i; k < j - 1; k++) {
                        route[k] = route[k + 2];
                    }
                    route[j - 1] = u;
                    route[j] = x;
                }
                else if (i > j) {
                    for (int k = i + 1; k > j + 2; k--) {
                        route[k] = route[k - 2];
                    }
                    route[j + 1] = u;
                    route[j + 2] = x;
                }
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move2_inter_impro(int *route1, int *route2, int &length1, int &length2, int &loading1, int &loading2,
    AcceptRule rule) {
    if (length1 < 4 || length2 < 3) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length1 - 2; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) + instance->get_customer_demand_(route1[ i + 1])
            > instance->max_vehicle_capa_) {
            continue;
        }

        for (int j = 0; j < length2 - 1; ++j) {
            original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                            instance->get_distance(route1[i + 1], route1[i + 2]) +
                            instance->get_distance(route2[j], route2[j + 1]);
            modified_cost = instance->get_distance(route1[i - 1], route1[i + 2]) +
                            instance->get_distance(route2[j], route1[i]) +
                            instance->get_distance(route1[i + 1], route2[j + 1]);

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                const int u = route1[i];
                const int x = route1[i + 1];
                for (int p = i; p < length1 - 2; ++p) {
                    route1[p] = route1[p + 2];
                }
                length1 -= 2;
                loading1 -= instance->get_customer_demand_(u);
                loading1 -= instance->get_customer_demand_(x);

                for (int q = length2 + 1; q > j + 2; q--) {
                    route2[q] = route2[q - 2];
                }
                route2[j + 1] = u;
                route2[j + 2] = x;
                length2 += 2;
                loading2 += instance->get_customer_demand_(u);
                loading2 += instance->get_customer_demand_(x);
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }
    end_loops:;

    return has_moved;
}

bool Leader::move3_intra_impro(int *route, const int length, AcceptRule rule) {
    if (length <= 4) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 2; ++i) {
        for (int j = 0; j < length - 1; j++) {
            if (j == i - 1 || j == i || j == i + 1) continue;

            if (i < j) {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[i + 2]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[i - 1], route[i + 2]) +
                                instance->get_distance(route[j], route[i + 1]) +
                                instance->get_distance(route[i], route[j + 1]);
            } else {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[i + 2]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[j], route[i + 1]) +
                                instance->get_distance(route[i], route[j + 1]) +
                                instance->get_distance(route[i - 1], route[i + 2]);
            }

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                const int u = route[i];
                const int x = route[i + 1];
                if (i < j) {
                    for (int k = i; k < j - 1; k++) {
                        route[k] = route[k + 2];
                    }
                    route[j - 1] = x;
                    route[j] = u;
                }
                else if (i > j) {
                    for (int k = i + 1; k > j + 2; k--) {
                        route[k] = route[k - 2];
                    }
                    route[j + 1] = x;
                    route[j + 2] = u;
                }
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move3_inter_impro(int *route1, int *route2, int &length1, int &length2, int &loading1, int &loading2,
    AcceptRule rule) {
    if (length1 < 4 || length2 < 3) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length1 - 2; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) + instance->get_customer_demand_(route1[ i + 1]) > instance->max_vehicle_capa_) {
            continue;
        }

        for (int j = 0; j < length2 - 1; ++j) {
            original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                            instance->get_distance(route1[i + 1], route1[i + 2]) +
                            instance->get_distance(route2[j], route2[j + 1]);
            modified_cost = instance->get_distance(route1[i - 1], route1[i + 2]) +
                            instance->get_distance(route2[j], route1[i + 1]) +
                            instance->get_distance(route1[i], route2[j + 1]);

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                const int u = route1[i];
                const int x = route1[i + 1];
                for (int p = i; p < length1 - 2; ++p) {
                    route1[p] = route1[p + 2];
                }
                length1 -= 2;
                loading1 -= instance->get_customer_demand_(u);
                loading1 -= instance->get_customer_demand_(x);

                for (int q = length2 + 1; q > j + 2; q--) {
                    route2[q] = route2[q - 2];
                }
                route2[j + 1] = x;
                route2[j + 2] = u;
                length2 += 2;
                loading2 += instance->get_customer_demand_(u);
                loading2 += instance->get_customer_demand_(x);
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move4_intra_impro(int* route, const int length, AcceptRule rule) {
    if (length < 5) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 2; ++i) {
        for (int j = i + 1; j < length - 1; ++j) {
            if (j == i + 1) {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                instance->get_distance(route[i], route[j + 1]);
            } else {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i], route[i + 1]) +
                                instance->get_distance(route[j - 1], route[j]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                instance->get_distance(route[j], route[i + 1]) +
                                instance->get_distance(route[j - 1], route[i]) +
                                instance->get_distance(route[i], route[j + 1]);
            }

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                swap(route[i], route[j]);
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }
    end_loops:;

    return has_moved;
}

bool Leader::move4_inter_impro(int *route1, int *route2, int& length1, int& length2, int &loading1,
    int &loading2, AcceptRule rule) {
    if (length1 < 3 || length2 < 3) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length1 - 1; ++i) {
        for (int j = 1; j < length2 - 1; ++j) {
            const int demand_I = instance->get_customer_demand_(route1[i]);
            const int demand_J = instance->get_customer_demand_(route2[j]);
            if (loading1 - demand_I + demand_J <= instance->max_vehicle_capa_ && loading2 - demand_J + demand_I <= instance->max_vehicle_capa_) {
                original_cost = instance->get_distance(route1[i - 1], route1[i]) + instance->get_distance(route1[i], route1[i + 1]) +
                                instance->get_distance(route2[j - 1], route2[j]) + instance->get_distance(route2[j], route2[j + 1]);
                modified_cost = instance->get_distance(route1[i - 1], route2[j]) + instance->get_distance(route2[j], route1[i + 1]) +
                                instance->get_distance(route2[j - 1], route1[i]) + instance->get_distance(route1[i], route2[j + 1]);

                change = modified_cost - original_cost;
                if (accept(rule, change)) {
                    swap(route1[i], route2[j]);
                    loading1 = loading1 - demand_I + demand_J;
                    loading2 = loading2 - demand_J + demand_I;
                    upper_cost += change;

                    has_moved = true;
                    goto end_loops;
                }
            }
        }
    }
    end_loops:;

    return has_moved;
}

bool Leader::move5_intra_impro(int *route, const int length, AcceptRule rule) {
    if (length < 5) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 3; ++i) {
        for (int j = i + 2; j < length - 1; ++j) {
            if (j == i + 2) {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[j]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                instance->get_distance(route[j], route[i]) +
                                instance->get_distance(route[i + 1], route[j + 1]);
            } else {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[i + 2]) +
                                instance->get_distance(route[j - 1], route[j]) +
                                instance->get_distance(route[j], route[j + 1]);
                modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                instance->get_distance(route[j], route[i + 2]) +
                                instance->get_distance(route[j - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[j + 1]);
            }
            change = modified_cost - original_cost;

            if (accept(rule, change)) {
                // node pair (route[i], route[i + 1]) will be changed with node route[j]
                if (j == i + 2) {
                    std::swap(route[i], route[j]);
                    std::swap(route[i + 1], route[j]);
                } else {
                    std::swap(route[i], route[j]);
                    const int x = route[i + 1];
                    for (int k = i + 1; k < j; ++k) {
                        route[k] = route[k + 1];
                    }
                    route[j] = x;
                }

                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move5_inter_impro(int *route1, int *route2, int &length1, int &length2, int &loading1, int &loading2,
    AcceptRule rule) {
    if (length1 < 4 || length2 < 4) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length1 - 2; ++i) {
        for (int j = 1; j < length2 - 1; ++j) {
            const int demand_pair = instance->get_customer_demand_(route1[i]) + instance->get_customer_demand_(route1[i + 1]);
            const int demand_J = instance->get_customer_demand_(route2[j]);
            if (loading1 - demand_pair + demand_J > instance->max_vehicle_capa_ || loading2 - demand_J + demand_pair
                > instance->max_vehicle_capa_) {
                continue;
            }

            original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                            instance->get_distance(route1[i + 1], route1[i + 2]) +
                            instance->get_distance(route2[j - 1], route2[j]) +
                            instance->get_distance(route2[j], route2[j + 1]);
            modified_cost = instance->get_distance(route1[i - 1], route2[j]) +
                            instance->get_distance(route2[j], route1[i + 2]) +
                            instance->get_distance(route2[j - 1], route1[i]) +
                            instance->get_distance(route1[i + 1], route2[j + 1]);

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                // node pair (route1[i], route1[i + 1]) will be changed with node route2[j]
                const int u = route1[i];
                const int x = route1[i + 1];
                route1[i] = route2[j];
                for (int p = i + 1; p < length1 - 1; ++p) {
                    route1[p] = route1[p + 1];
                }
                length1--;
                loading1 = loading1 - demand_pair + demand_J;

                for (int q = length2; q > j + 1; q--) {
                    route2[q] = route2[q - 1];
                }
                route2[j] = u;
                route2[j + 1] = x;
                length2++;
                loading2 = loading2 - demand_J + demand_pair;

                upper_cost += change;
                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move6_intra_impro(int *route, const int length, AcceptRule rule) {
    if (length < 6) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 4; ++i) {
        for (int j = i + 2; j < length - 2; ++j) {
            if (j == i + 2) {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[j]) +
                                instance->get_distance(route[j + 1], route[j + 2]);
                modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                instance->get_distance(route[j + 1], route[i]) +
                                instance->get_distance(route[i + 1], route[j + 2]);
            } else {
                original_cost = instance->get_distance(route[i - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[i + 2]) +
                                instance->get_distance(route[j - 1], route[j]) +
                                instance->get_distance(route[j + 1], route[j + 2]);
                modified_cost = instance->get_distance(route[i - 1], route[j]) +
                                instance->get_distance(route[j + 1], route[i + 2]) +
                                instance->get_distance(route[j - 1], route[i]) +
                                instance->get_distance(route[i + 1], route[j + 2]);
            }
            change = modified_cost - original_cost;

            if (accept(rule, change)) {
                swap(route[i], route[j]);
                swap(route[i + 1], route[j + 1]);
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move6_inter_impro(int *route1, int *route2, int& length1, int& length2, int &loading1,
    int &loading2, AcceptRule rule) {
    if (length1 < 4 || length2 < 4 || (length1 == 4 && length2 == 4)) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length1 - 2; ++i) {
        for (int j = 1; j < length2 - 2; ++j) {
            const int demand_I_pair = instance->get_customer_demand_(route1[i]) +
                                      instance->get_customer_demand_(route1[i + 1]);
            const int demand_J_pair = instance->get_customer_demand_(route2[j]) +
                                      instance->get_customer_demand_(route2[j + 1]);
            if (loading1 - demand_I_pair + demand_J_pair > instance->max_vehicle_capa_ ||
                loading2 - demand_J_pair + demand_I_pair > instance->max_vehicle_capa_) {
                continue;
            }

            original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                            instance->get_distance(route1[i + 1], route1[i + 2]) +
                            instance->get_distance(route2[j - 1], route2[j]) +
                            instance->get_distance(route2[j + 1], route2[j + 2]);
            modified_cost = instance->get_distance(route1[i - 1], route2[j]) +
                            instance->get_distance(route2[j + 1], route1[i + 2]) +
                            instance->get_distance(route2[j - 1], route1[i]) +
                            instance->get_distance(route1[i + 1], route2[j + 2]);
            change = modified_cost - original_cost;

            if (accept(rule, change)) {
                swap(route1[i], route2[j]);
                swap(route1[i + 1], route2[j + 1]);
                loading1 = loading1 - demand_I_pair + demand_J_pair;
                loading2 = loading2 - demand_J_pair + demand_I_pair;
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move7_intra_impro(int *route, const int length, AcceptRule rule) {
    if (length < 5) return false;

    bool has_moved = false;

    double original_cost, modified_cost, change;
    for (int i = 1; i < length - 2; ++i) {
        for (int j = i + 1; j < length - 1; ++j) {
            // Calculate the cost difference between the old route and the new route obtained by swapping arcs
            original_cost = instance->get_distance(route[i - 1], route[i]) +
                            instance->get_distance(route[j], route[j + 1]);
            modified_cost = instance->get_distance(route[i - 1], route[j]) +
                            instance->get_distance(route[i], route[j + 1]);

            change = modified_cost - original_cost; // negative represents the cost reduction
            if (accept(rule, change)) {
                // update current solution
                reverse(route + i, route + j + 1);
                upper_cost += change;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move8_inter_impro(int* route1, int* route2, int& length1, int& length2, int& loading1, int& loading2,
    AcceptRule rule) {
    if (length1 < 3 || length2 < 3) return false;

    memset(temp_r1, 0, sizeof(int) * node_cap);
    memset(temp_r2, 0, sizeof(int) * node_cap);

    bool has_moved = false;

    double original_cost, modified_cost, change;


    int partial_dem_r1 = 0; // the partial demand of route r1, i.e., the head partial route
    for (int n1 = 0; n1 < length1 - 1; ++n1) {
        partial_dem_r1 += instance->get_customer_demand_(route1[n1]);

        int partial_dem_r2 = 0;
        for (int n2 = 0; n2 < length2 - 1; ++n2) {
            if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue; // the same as the current situation, just skip it.
            partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

            if (partial_dem_r1 + partial_dem_r2 > instance->max_vehicle_capa_ ||
                loading1 - partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_) continue;

            original_cost = instance->get_distance(route1[n1], route1[n1 + 1]) +
                            instance->get_distance(route2[n2], route2[n2 + 1]);
            modified_cost = instance->get_distance(route1[n1], route2[n2]) +
                            instance->get_distance(route1[n1 + 1], route2[n2 + 1]);

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                // update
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
                const int new_dem_sum_1 = partial_dem_r1 + partial_dem_r2;
                const int new_dem_sum_2 = loading1 - partial_dem_r1 + loading2 - partial_dem_r2;
                loading1 = new_dem_sum_1;
                loading2 = new_dem_sum_2;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

bool Leader::move9_inter_impro(int *route1, int *route2, int &length1, int &length2, int &loading1, int &loading2,
    AcceptRule rule) {
    if (length1 < 3 || length2 < 3) return false;

    memset(temp_r1, 0, sizeof(int) * node_cap);

    bool has_moved = false;

    double original_cost, modified_cost, change;

    int partial_dem_r1 = 0; // the partial demand of route r1, i.e., the head partial route
    for (int n1 = 0; n1 < length1 - 1; ++n1) {
        partial_dem_r1 += instance->get_customer_demand_(route1[n1]);

        int partial_dem_r2 = 0;
        for (int n2 = 0; n2 < length2 - 1; ++n2) {
            if ((n1 == 0 && n2 == 0) || (n1 == length1 - 2 && n2 == length2 - 2)) continue;
            partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

            if (partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_
                || partial_dem_r2 + loading1 - partial_dem_r1 > instance->max_vehicle_capa_) continue;

            original_cost = instance->get_distance(route1[n1], route1[n1 + 1]) +
                            instance->get_distance(route2[n2], route2[n2 + 1]);
            modified_cost = instance->get_distance(route1[n1], route2[n2 + 1]) +
                            instance->get_distance(route2[n2], route1[n1 + 1]);

            change = modified_cost - original_cost;
            if (accept(rule, change)) {
                // update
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
                const int new_dem_sum_1 = partial_dem_r1 + loading2 - partial_dem_r2;
                const int new_dem_sum_2 = partial_dem_r2 + loading1 - partial_dem_r1;
                loading1 = new_dem_sum_1;
                loading2 = new_dem_sum_2;

                has_moved = true;
                goto end_loops;
            }
        }
    }

    end_loops:;

    return has_moved;
}

std::ostream& operator<<(std::ostream& os, const Leader& leader) {
    os << "Route Capacity: " << leader.route_cap << "\n";
    os << "Node Capacity: " << leader.node_cap << "\n";
    os << "Number of Routes: " << leader.num_routes << "\n";
    os << "Upper Cost: " << leader.upper_cost << "\n";

    os << "Number of Nodes per route (upper): ";
    for (int i = 0; i < leader.route_cap; ++i) {
        os << leader.num_nodes_per_route[i] << " ";
    }
    os << "\n";

    os << "Demand sum per route: ";
    for (int i = 0; i < leader.route_cap; ++i) {
        os << leader.demand_sum_per_route[i] << " ";
    }
    os << "\n";

    os << "Upper Routes: \n";
    for (int i = 0; i < leader.route_cap; ++i) {
        os << "Route " << i << ": ";
        for (int j = 0; j < leader.node_cap; ++j) {
            os << leader.routes[i][j] << " ";
        }
        os << "\n";
    }

    return os;
}
