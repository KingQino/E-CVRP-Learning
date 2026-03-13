//
// Created by Yinghao Qin on 21/01/2026.
//

#include "leader_sequential.hpp"
#include <chrono>
#include <iomanip>

LeaderSequential::LeaderSequential(std::mt19937& engine, Case *instance, Preprocessor *preprocessor)
    : Leader(engine, instance, preprocessor),
      op_selector(0, kNumOps - 1) {

    // Initialize temporary solution buffers
    pool_routes_ = new int*[route_cap];
    pool_buf_    = new int[route_cap * node_cap];
    for (int r = 0; r < route_cap; ++r) {
        pool_routes_[r] = pool_buf_ + r * node_cap;
        std::memset(pool_routes_[r], 0, sizeof(int) * node_cap);
    }

    this->v_routes = new int*[route_cap];
    this->touched = new uint8_t[route_cap];
    memset(this->touched, 0, sizeof(uint8_t) * route_cap);
    this->v_num_nodes_per_route = new int[route_cap];
    memset(this->v_num_nodes_per_route, 0, sizeof(int) * route_cap);
    this->v_demand_sum_per_route = new int [route_cap];
    memset(this->v_demand_sum_per_route, 0, sizeof(int) * route_cap);

    this->luby_iter = 1;
    this->max_chain_len = preprocessor->params.max_chain_length;
    this->enable_op_profile = preprocessor->params.enable_logging;

    ops = {
        &LeaderSequential::op_relocate_intra,
        &LeaderSequential::op_relocate_inter,
        &LeaderSequential::op_swap_intra,
        &LeaderSequential::op_swap_inter,
        &LeaderSequential::op_2opt_intra,
        &LeaderSequential::op_2opt_inter_h2h,
        &LeaderSequential::op_2opt_inter_h2t,
        &LeaderSequential::op_relocate_inter_empty
    };

    ops_no_cost = {
        &LeaderSequential::op_relocate_intra_no_cost,
        &LeaderSequential::op_relocate_inter_no_cost,
        &LeaderSequential::op_swap_intra_no_cost,
        &LeaderSequential::op_swap_inter_no_cost,
        &LeaderSequential::op_2opt_intra_no_cost,
        &LeaderSequential::op_2opt_inter_h2h_no_cost,
        &LeaderSequential::op_2opt_inter_h2t_no_cost,
        &LeaderSequential::op_relocate_inter_empty_no_cost
    };
}

LeaderSequential::~LeaderSequential() noexcept {
    delete[] pool_buf_;
    delete[] pool_routes_;

    delete[] this->v_routes;
    delete[] this->touched;
    delete[] this->v_num_nodes_per_route;
    delete[] this->v_demand_sum_per_route;
}

bool LeaderSequential::neighbourhood_explore(Individual* ind, const double &history_val) {
    start_chain(ind);
    history_cost = history_val;

    const int chain_length = next_luby_length();

    for (int step = 0; step < chain_length; ++step) {
        const bool has_moved = apply_random_operator_step();
        if (!has_moved) continue;

        const double change = v_upper_cost - upper_cost;
        if (accept(AcceptRule::Late, change)) {
            export_working_individual(ind);
            return true;
        }
    }

    return false;
}

void LeaderSequential::on_after_load(const Individual *ind) {
    base_ind_ = ind;
    v_num_routes = ind->num_routes;
    v_upper_cost = ind->upper_cost;

    memcpy(v_num_nodes_per_route , ind->num_nodes_per_route, sizeof(int)*route_cap);
    memcpy(v_demand_sum_per_route, ind->demand_sum_per_route, sizeof(int)*route_cap);

    for (int r = 0; r < v_num_routes; ++r) v_routes[r] = ind->routes[r];

    std::memset(touched, 0, sizeof(uint8_t) * route_cap);
}

void LeaderSequential::start_chain(const Individual* ind) {
    load_individual(ind);
}

bool LeaderSequential::apply_random_operator_step() {
    const int op = op_selector(random_engine);
    if (enable_op_profile) {
        const auto t0 = std::chrono::high_resolution_clock::now();
        const bool has_moved = (this->*ops[op])();
        op_time_sec[op] += std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - t0).count();
        ++op_call_counts[op];
        if (has_moved) ++op_move_counts[op];
        return has_moved;
    }
    return (this->*ops[op])();
}

bool LeaderSequential::apply_random_operator_step_no_cost() {
    const int op = op_selector(random_engine);
    return (this->*ops_no_cost[op])();
}

void LeaderSequential::export_working_individual(Individual* ind) {
    materialize_working_solution(ind);
}

int LeaderSequential::next_chain_length() {
    return next_luby_length();
}

void LeaderSequential::reset_chain_length() noexcept {
    luby_iter = 1;  // luby_value_u64() expects 1-based index
}

void LeaderSequential::write_operator_profile(std::ostream& os) const {
    os << "leader_sequential_operator_profile\n";
    os << std::left
       << std::setw(24) << "operator"
       << std::right
       << std::setw(10) << "calls"
       << std::setw(10) << "moves"
       << std::setw(16) << "move_rate(%)"
       << std::setw(14) << "time_sec"
       << std::setw(16) << "avg_us/call"
       << "\n";
    os << std::string(90, '-') << "\n";

    for (int op = 0; op < kNumOps; ++op) {
        const long calls = op_call_counts[op];
        const long moves = op_move_counts[op];
        const double move_rate_pct = calls > 0 ? (100.0 * static_cast<double>(moves) / static_cast<double>(calls)) : 0.0;
        const double avg_us_per_call = calls > 0 ? (1e6 * op_time_sec[op] / static_cast<double>(calls)) : 0.0;

        os << std::left << std::setw(24) << kOpLabels[op]
           << std::right
           << std::setw(10) << calls
           << std::setw(10) << moves
           << std::setw(16) << std::fixed << std::setprecision(3) << move_rate_pct
           << std::setw(14) << std::fixed << std::setprecision(6) << op_time_sec[op]
           << std::setw(16) << std::fixed << std::setprecision(3) << avg_us_per_call
           << "\n";
    }
}

bool LeaderSequential::perform_intra(const IntraFn fn) {
    if (v_num_routes <= 0) return false;

    dist_route.param(Param(0, v_num_routes - 1));
    const int r = dist_route(random_engine);

    ensure_writable(r);

    int* route = v_routes[r]; // length includes both depots: route[0]=depot, route[length-1]=depot
    const int length = v_num_nodes_per_route[r];

    if ((this->*fn)(route, length)) return true;

    return false;
}

bool LeaderSequential::perform_inter(const InterFn fn) {
    if (v_num_routes <= 1) return false;

    dist_route.param(Param(0, v_num_routes - 1));

    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r2 == r1);

    ensure_writable(r1);
    ensure_writable(r2);

    int* route1   = v_routes[r1];
    int* route2   = v_routes[r2];
    int& length1  = v_num_nodes_per_route[r1];
    int& length2  = v_num_nodes_per_route[r2];
    int& loading1 = v_demand_sum_per_route[r1];
    int& loading2 = v_demand_sum_per_route[r2];

    bool has_moved = false;

    has_moved = (this->*fn)(route1, route2, length1, length2, loading1, loading2);

    if (has_moved) {
        clean_empty_v_routes(r1, r2);
    }

    return has_moved;
}

bool LeaderSequential::perform_inter_empty(const InterFn fn) {
    if (v_num_routes <= 0 || v_num_routes >= route_cap) return false;

    dist_route.param(Param(0, v_num_routes - 1));
    const int r1 = dist_route(random_engine);
    const int r2 = v_num_routes; // first empty slot (new route index)

    ensure_writable(r1);
    ensure_empty_writable(r2);

    int* route1   = v_routes[r1];
    int* route2   = v_routes[r2];
    int& length1  = v_num_nodes_per_route[r1];
    int& length2  = v_num_nodes_per_route[r2];
    int& loading1 = v_demand_sum_per_route[r1];
    int& loading2 = v_demand_sum_per_route[r2];

    bool has_moved = false;
    has_moved = (this->*fn)(route1, route2, length1, length2, loading1, loading2);

    if (has_moved) v_num_routes++;

    return has_moved;
}

void LeaderSequential::clean_empty_v_routes(const int r1, const int r2) {
    auto remove_if_empty = [&](const int route) {
        if (v_demand_sum_per_route[route] == 0 && v_num_routes > 0) {
            const int last = v_num_routes - 1;

            // 1) swap working pointers + metadata + touched
            std::swap(v_routes[route], v_routes[last]);
            std::swap(v_demand_sum_per_route[route], v_demand_sum_per_route[last]);
            std::swap(v_num_nodes_per_route[route], v_num_nodes_per_route[last]);
            std::swap(touched[route], touched[last]);

            // ✅ 2) 关键：pool ownership 也要跟着 swap
            std::swap(pool_routes_[route], pool_routes_[last]);

            // 3) 清理 last（现在 last 是“要移除的空路线”）
            if (touched[last]) {
                // touched[last]==1 => v_routes[last] == temp_pool_routes[last] (不变式成立)
                std::memset(v_routes[last], 0, sizeof(int) * node_cap);
            }
            v_num_nodes_per_route[last] = 0;
            v_demand_sum_per_route[last] = 0;
            touched[last] = 0;

            v_num_routes--;
        }
    };

    if (v_demand_sum_per_route[r1] == 0 || v_demand_sum_per_route[r2] == 0) {
        const int empty_r = (v_demand_sum_per_route[r1] == 0) ? r1 : r2;
        remove_if_empty(empty_r);
    }

    std::fill(v_num_nodes_per_route  + v_num_routes, v_num_nodes_per_route  + route_cap, 0);
    std::fill(v_demand_sum_per_route + v_num_routes, v_demand_sum_per_route + route_cap, 0);
    std::fill(touched + v_num_routes, touched + route_cap, 0);

// #ifndef NDEBUG
//     for (int r = 0; r < v_num_routes; ++r) {
//         if (touched[r]) {
//             // touched=1 时必须指向属于自己的 pool buffer
//             assert(v_routes[r] == pool_routes_[r]);
//         }
//     }
// #endif
}


bool LeaderSequential::node_relocate_intra_on(int *route, int length) {
    if (length < 4) return false;

    // randomly select i and j
    dist_i.param(Param(1, length - 2));
    const int i = dist_i(random_engine);
    dist_j.param(Param(1, length - 3));
    const int t = dist_j(random_engine);
    const int j = (t >= i) ? (t + 1) : t;

    double original_cost, modified_cost;

    // moving node v
    const int u = route[i - 1];   // predecessor of v
    const int v = route[i];       // relocated node
    const int w = route[i + 1];   // successor of v

    if (i < j) {
        const int x = route[j];       // insertion predecessor
        const int y = route[j + 1];   // insertion successor

        // removed edges: (u,v), (v,w), (x,y)
        // added edges:   (u,w), (x,v), (v,y)

        original_cost = instance->get_distance(u, v) +
                        instance->get_distance(v, w) +
                        instance->get_distance(x, y);

        modified_cost = instance->get_distance(u, w) +
                        instance->get_distance(x, v) +
                        instance->get_distance(v, y);
    } else {
        const int x = route[j - 1];
        const int y = route[j];

        // removed edges: (u,v), (v,w), (x,y)
        // added edges:   (u,w), (x,v), (v,y)

        original_cost = instance->get_distance(u, v) +
                        instance->get_distance(v, w) +
                        instance->get_distance(x, y);

        modified_cost = instance->get_distance(u, w) +
                        instance->get_distance(x, v) +
                        instance->get_distance(v, y);
    }

    relocate_pos(route, i, j);

    v_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::node_swap_intra_on(int *route, int length) {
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

    swap(route[i], route[j]);
    v_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::two_opt_intra_on(int *route, int length) {
    if (length < 5) return false;

    // randomly select i and j
    dist_i.param(Param(1, length - 3));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 1, length - 2));
    const int j = dist_j(random_engine);

    const int u = route[i - 1];
    const int v = route[i];
    const int x = route[j];
    const int y = route[j + 1];

    // Calculate the cost difference between the old route and the new route obtained by swapping arcs
    const double original_cost = instance->get_distance(u, v) + instance->get_distance(x, y);
    const double modified_cost = instance->get_distance(u, x) + instance->get_distance(v, y);

    std::reverse(route + i, route + j + 1);

    v_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::node_relocate_inter_on(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {

    if (length1 < 3 || length2 < 3) return false;

    // count all possible r1 indices
    int count_possible_r1_idx = 0;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            ++count_possible_r1_idx;
        }
    }
    if (count_possible_r1_idx == 0) return false; // no possible r1 index, then return false

    dist_i.param(Param(0, count_possible_r1_idx - 1));
    int pick = dist_i(random_engine);

    // select the r1 index based on the random pick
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

    v_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::node_swap_inter_on(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    // reservoir sampling
    // find all feasible (i, j) pairs and uniformly select one feasible (i, j) pair
    int chosen_i = -1, chosen_j = -1;
    int64_t seen = 0;

    for (int i = 1; i <= length1 - 2; ++i) {
        const int demand_i = instance->get_customer_demand_(route1[i]);

        for (int j = 1; j <= length2 - 2; ++j) {
            const int demand_j = instance->get_customer_demand_(route2[j]);

            // capacity feasibility check
            if (loading1 - demand_i + demand_j > instance->max_vehicle_capa_) continue;
            if (loading2 - demand_j + demand_i > instance->max_vehicle_capa_) continue;

            // (i,j) is feasible -> 参与均匀抽样
            ++seen;

            // 以 1/seen 的概率替换当前候选
            // 用 64-bit 避免 seen 很大时溢出
            dist_pick.param(Param64(1, seen));
            if (dist_pick(random_engine) == 1) {
                chosen_i = i;
                chosen_j = j;
            }
        }
    }

    if (chosen_i < 0) return false; // 没有任何可行对

    // 执行选中的交换并更新 cost / loading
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

    std::swap(route1[i], route2[j]);
    loading1 = loading1 - demand_I + demand_J;
    loading2 = loading2 - demand_J + demand_I;

    v_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::two_opt_inter_h2h_on(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    memset(temp_r1, 0, sizeof(int) * node_cap);
    memset(temp_r2, 0, sizeof(int) * node_cap);

    bool has_moved = false;

    // randomly select n1
    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0; // the partial demand of route r1, i.e. the head partial route
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    // 本来应该是随机选择n2, 但是为了方便处理route2的载重和节点数量等信息，这里改为顺序遍历尝试，直到找到一个可行的移动位置则提前结束
    // Originally, n2 should be randomly selected. However, to facilitate the handling of route2's load and node count information,
    // here we change it to sequentially traverse and try, until a feasible move position is found
    int partial_dem_r2 = 0;
    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue; // the same as the current situation, just skip it.
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + partial_dem_r2 > instance->max_vehicle_capa_ ||
            loading1 - partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_) continue;

        const double original_cost = instance->get_distance(route1[n1], route1[n1 + 1]) +
                                     instance->get_distance(route2[n2], route2[n2 + 1]);
        const double modified_cost = instance->get_distance(route1[n1], route2[n2]) +
                                     instance->get_distance(route1[n1 + 1], route2[n2 + 1]);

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

        v_upper_cost += modified_cost - original_cost;

        has_moved = true;
        break;
    }

    return has_moved;
}

bool LeaderSequential::two_opt_inter_h2t_on(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    memset(temp_r1, 0, sizeof(int) * node_cap);

    bool has_moved = false;

    // randomly select n1
    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0; // the partial demand of route r1, i.e. the head partial route
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int partial_dem_r2 = 0;
    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == 0 && n2 == 0) || (n1 == length1 - 2 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_ ||
            partial_dem_r2 + loading1 - partial_dem_r1 > instance->max_vehicle_capa_) continue;

        const double original_cost = instance->get_distance(route1[n1], route1[n1 + 1]) +
                                     instance->get_distance(route2[n2], route2[n2 + 1]);
        const double modified_cost = instance->get_distance(route1[n1], route2[n2 + 1]) +
                                     instance->get_distance(route2[n2], route1[n1 + 1]);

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

        v_upper_cost += modified_cost - original_cost;

        has_moved = true;
        break;
    }

    return has_moved;
}

bool LeaderSequential::node_relocate_to_empty_on(int *route1, int *route2, int &length1, int &length2, int &loading1,
    int &loading2) {

    route2[0] = instance->depot_;
    route2[1] = instance->depot_;
    length2 = 2;
    loading2 = 0;

    if (length1 < 4) return false; // make sure it won't generate empty route

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);
    const int x = route1[i];


    const double original_cost = instance->get_distance(route1[i - 1], x) +
                                 instance->get_distance(x, route1[i + 1]);
    const double modified_cost = instance->get_distance(route1[i - 1], route1[i + 1]) +
                                 instance->get_distance(route2[0], x) +
                                 instance->get_distance(x, route2[1]);

    for (int p = i; p < length1 - 1; p++) {
        route1[p] = route1[p + 1];
    }
    length1--;
    loading1 -= instance->get_customer_demand_(x);

    route2[1] = x;
    length2 = 3;
    loading2 += instance->get_customer_demand_(x);

    v_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::node_relocate_intra_direct_on(int *route, const int length) {
    if (length < 4) return false;

    dist_i.param(Param(1, length - 2));
    const int i = dist_i(random_engine);
    dist_j.param(Param(1, length - 3));
    const int t = dist_j(random_engine);
    const int j = (t >= i) ? (t + 1) : t;

    relocate_pos(route, i, j);
    return true;
}

bool LeaderSequential::node_swap_intra_direct_on(int *route, const int length) {
    if (length < 6) return false;

    dist_i.param(Param(1, length - 4));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 2, length - 2));
    const int j = dist_j(random_engine);

    std::swap(route[i], route[j]);
    return true;
}

bool LeaderSequential::two_opt_intra_direct_on(int *route, const int length) {
    if (length < 5) return false;

    dist_i.param(Param(1, length - 3));
    const int i = dist_i(random_engine);
    dist_j.param(Param(i + 1, length - 2));
    const int j = dist_j(random_engine);

    std::reverse(route + i, route + j + 1);
    return true;
}

bool LeaderSequential::node_relocate_inter_direct_on(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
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
            if (pick-- == 0) {
                i_selected = i;
                break;
            }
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

bool LeaderSequential::node_swap_inter_direct_on(int *route1, int *route2, int &length1, int &length2, int &loading1,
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
            dist_pick.param(Param64(1, seen));
            if (dist_pick(random_engine) == 1) {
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

bool LeaderSequential::two_opt_inter_h2h_direct_on(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    memset(temp_r1, 0, sizeof(int) * node_cap);
    memset(temp_r2, 0, sizeof(int) * node_cap);

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int partial_dem_r2 = 0;
    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == length1 - 2 && n2 == 0) || (n1 == 0 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + partial_dem_r2 > instance->max_vehicle_capa_ ||
            loading1 - partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_) {
            continue;
        }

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

        return true;
    }

    return false;
}

bool LeaderSequential::two_opt_inter_h2t_direct_on(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    if (length1 < 3 || length2 < 3) return false;

    memset(temp_r1, 0, sizeof(int) * node_cap);

    dist_i.param(Param(0, length1 - 2));
    const int n1 = dist_i(random_engine);
    int partial_dem_r1 = 0;
    for (int i = 0; i <= n1; i++) {
        partial_dem_r1 += instance->get_customer_demand_(route1[i]);
    }

    int partial_dem_r2 = 0;
    for (int n2 = 0; n2 < length2 - 1; ++n2) {
        if ((n1 == 0 && n2 == 0) || (n1 == length1 - 2 && n2 == length2 - 2)) continue;
        partial_dem_r2 += instance->get_customer_demand_(route2[n2]);

        if (partial_dem_r1 + loading2 - partial_dem_r2 > instance->max_vehicle_capa_ ||
            partial_dem_r2 + loading1 - partial_dem_r1 > instance->max_vehicle_capa_) {
            continue;
        }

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

        return true;
    }

    return false;
}

bool LeaderSequential::node_relocate_to_empty_direct_on(int *route1, int *route2, int &length1, int &length2,
    int &loading1, int &loading2) {
    route2[0] = instance->depot_;
    route2[1] = instance->depot_;
    length2 = 2;
    loading2 = 0;

    if (length1 < 4) return false;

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

bool LeaderSequential::op_relocate_intra() {
    return perform_intra(&LeaderSequential::node_relocate_intra_on); // M1
}
bool LeaderSequential::op_relocate_inter() {
    return perform_inter(&LeaderSequential::node_relocate_inter_on); // M2
}
bool LeaderSequential::op_swap_intra() {
    return perform_intra(&LeaderSequential::node_swap_intra_on);     // M3
}
bool LeaderSequential::op_swap_inter() {
    return perform_inter(&LeaderSequential::node_swap_inter_on);     // M4
}
bool LeaderSequential::op_2opt_intra() {
    return perform_intra(&LeaderSequential::two_opt_intra_on);       // M5
}
bool LeaderSequential::op_2opt_inter_h2h() {
    return perform_inter(&LeaderSequential::two_opt_inter_h2h_on);  // M6
}
bool LeaderSequential::op_2opt_inter_h2t() {
    return perform_inter(&LeaderSequential::two_opt_inter_h2t_on);  // M7
}
bool LeaderSequential::op_relocate_inter_empty() {
    return perform_inter_empty(&LeaderSequential::node_relocate_to_empty_on); // M8
}

bool LeaderSequential::op_relocate_intra_no_cost() {
    return perform_intra(&LeaderSequential::node_relocate_intra_direct_on); // M1
}
bool LeaderSequential::op_relocate_inter_no_cost() {
    return perform_inter(&LeaderSequential::node_relocate_inter_direct_on); // M2
}
bool LeaderSequential::op_swap_intra_no_cost() {
    return perform_intra(&LeaderSequential::node_swap_intra_direct_on);     // M3
}
bool LeaderSequential::op_swap_inter_no_cost() {
    return perform_inter(&LeaderSequential::node_swap_inter_direct_on);     // M4
}
bool LeaderSequential::op_2opt_intra_no_cost() {
    return perform_intra(&LeaderSequential::two_opt_intra_direct_on);       // M5
}
bool LeaderSequential::op_2opt_inter_h2h_no_cost() {
    return perform_inter(&LeaderSequential::two_opt_inter_h2h_direct_on);   // M6
}
bool LeaderSequential::op_2opt_inter_h2t_no_cost() {
    return perform_inter(&LeaderSequential::two_opt_inter_h2t_direct_on);   // M7
}
bool LeaderSequential::op_relocate_inter_empty_no_cost() {
    return perform_inter_empty(&LeaderSequential::node_relocate_to_empty_direct_on); // M8
}

void LeaderSequential::materialize_working_solution(Individual* ind) {
    ind->upper_cost = v_upper_cost;
    ind->num_routes = v_num_routes;
    std::memcpy(ind->num_nodes_per_route,  v_num_nodes_per_route,  sizeof(int) * route_cap);
    std::memcpy(ind->demand_sum_per_route, v_demand_sum_per_route, sizeof(int) * route_cap);

    if (ind != base_ind_) {
        // Exporting to a different Individual (e.g. SHSCS chain candidate) is alias-safe:
        // copy directly from current working route pointers without forcing untouched routes
        // into the CoW pool.
        for (int r = 0; r < v_num_routes; ++r) {
            std::memcpy(ind->routes[r], v_routes[r], sizeof(int) * node_cap);
        }
        return;
    }

    // Writing back to the original chain base can alias through route pointer permutations
    // (e.g. route removals/swaps), so materialize all sources into the private pool first.
    for (int r = 0; r < v_num_routes; ++r) {
        ensure_writable(r);
    }

    for (int r = 0; r < v_num_routes; ++r) {
        std::memcpy(ind->routes[r], v_routes[r], sizeof(int) * node_cap);
    }
}

int LeaderSequential::luby_value_u64(uint64_t i) noexcept {
    // i is 1-based
    while (true) {
        // find smallest k s.t. (2^k - 1) >= i
        uint64_t k = 1;
        while (((static_cast<uint64_t>(1) << k) - 1) < i) ++k;

        const uint64_t m = (static_cast<uint64_t>(1) << k) - 1;
        if (i == m) {
            return static_cast<int>(static_cast<uint64_t>(1) << (k - 1));
        }

        // fold into the previous block
        i = i - (static_cast<uint64_t>(1) << (k - 1)) + 1;
    }
}

int LeaderSequential::next_luby_length() {
    const int v = luby_value_u64(luby_iter);
    ++luby_iter;
    return std::min(v, max_chain_len);
}
