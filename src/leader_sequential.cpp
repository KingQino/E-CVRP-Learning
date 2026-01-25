//
// Created by Yinghao Qin on 21/01/2026.
//

#include "leader_sequential.hpp"

LeaderSequential::LeaderSequential(std::mt19937& engine, Case *instance, Preprocessor *preprocessor)
    : Leader(engine, instance, preprocessor) {

    // Initialize temporary solution buffers
    this->temp_routes = new int *[route_cap];
    for (int i = 0; i < route_cap; ++i) {
        this->temp_routes[i] = new int[node_cap];
        memset(this->temp_routes[i], 0, sizeof(int) * node_cap);
    }
    this->temp_num_routes = 0;
    this->temp_num_nodes_per_route = new int[route_cap];
    memset(this->temp_num_nodes_per_route, 0, sizeof(int) * route_cap);
    this->temp_demand_sum_per_route = new int [route_cap];
    memset(this->temp_demand_sum_per_route, 0, sizeof(int) * route_cap);
    this->temp_upper_cost = 0.0;

    this->luby_iter = 1;
    this->max_chain_len = 1024; // Set maximum chain length, could be parameterised later

    dist_move_selector = std::uniform_int_distribution<int>(0, 7); // Placeholder, can be expanded for more operators
}

void LeaderSequential::on_after_load(const Individual *ind) {
    // Initialize the temporary solution as the loaded individual
    this->temp_upper_cost = this->upper_cost;
    this->temp_num_routes = this->num_routes;
    memcpy(this->temp_num_nodes_per_route, this->num_nodes_per_route, sizeof(int) * this->route_cap);
    memcpy(this->temp_demand_sum_per_route, this->demand_sum_per_route, sizeof(int) * this->route_cap);
    for (int i = 0; i < this->num_routes; ++i) {
        memcpy(this->temp_routes[i], this->routes[i], sizeof(int) * this->node_cap);
    }
}

int LeaderSequential::luby_value_u64(uint64_t i) {
    uint64_t k = 1;
    while (((static_cast<uint64_t>(1) << k) - 1) < i) ++k;

    const uint64_t m = (static_cast<uint64_t>(1) << k) - 1;
    if (i == m) return static_cast<int>(static_cast<uint64_t>(1) << (k - 1));

    return luby_value_u64(i - (static_cast<uint64_t>(1) << (k - 1)) + 1);
}

int LeaderSequential::next_luby_length() {
    const int v = luby_value_u64(luby_iter);
    ++luby_iter;
    return std::min(v, max_chain_len);
}

void LeaderSequential::reset_luby() {
    luby_iter = 1;
}

bool LeaderSequential::neighbourhood_explore(Individual* ind, const double &history_val) {
    load_individual(ind);

    const int chain_length = next_luby_length();

    bool is_successful = false;
    for (int step = 0; step < chain_length; ++step) {
        bool has_moved = false;

        // randomly select a heuristic/operator
        switch (dist_move_selector(random_engine)) {
            case 0:
                has_moved = two_opt_intra_sample();
                break;
            case 1:
                has_moved = two_opt_inter_sample_head_to_head();
                break;
            case 2:
                has_moved = two_opt_inter_sample_head_to_tail();
                break;
            case 3:
                has_moved = node_relocation_intra_sample();
                break;
            case 4:
                has_moved = node_relocation_inter_sample();
                break;
            case 5:
                has_moved = node_swap_intra_sample();
                break;
            case 6:
                has_moved = node_swap_inter_sample();
                break;
            case 7:
                has_moved = node_relocation_inter_sample_to_empty_route();
                break;
            default:
                break;
        }

        if (has_moved && (temp_upper_cost < history_val || temp_upper_cost < upper_cost) ) {
            is_successful = true;
            break;
        }
    }

    if (is_successful) {
        // Apply the accepted temporary solution to the individual
        ind->upper_cost = this->temp_upper_cost;
        ind->num_routes = this->temp_num_routes;
        memcpy(ind->num_nodes_per_route, this->temp_num_nodes_per_route, sizeof(int) * this->route_cap);
        memcpy(ind->demand_sum_per_route, this->temp_demand_sum_per_route, sizeof(int) * this->route_cap);
        for (int i = 0; i < this->temp_num_routes; ++i) {
            memcpy(ind->routes[i], this->temp_routes[i], sizeof(int) * this->node_cap);
        }
    }

    return is_successful;
}

/**
 * @brief Sample a random intra-route 2-opt move for Sequential Heuristic Chain Sampling (SHCS).
 *
 * This operator randomly selects a route from the current temporary solution and
 * applies a single 2-opt move by reversing a randomly chosen segment of that route.
 * The move is always executed once sampled, and the temporary objective value
 * (temp_upper_cost) is updated using a constant-time cost difference evaluation.
 *
 * Note that this function does not perform any acceptance test (e.g., late acceptance);
 * acceptance is handled externally by the SHCS control logic.
 *
 * @return true if a valid 2-opt move is applied (i.e., route length is sufficient);
 *         false otherwise.
 */
bool LeaderSequential::two_opt_intra_sample() {
    if (temp_num_routes <= 0) return false;

    // randomly select the route
    dist_route.param(Param(0, temp_num_routes - 1));
    const int r = dist_route(random_engine);

    int* route = temp_routes[r]; // length includes both depots: route[0]=depot, route[length-1]=depot
    const int length = temp_num_nodes_per_route[r];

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

    temp_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::two_opt_inter_sample_head_to_head() {
    if (temp_num_routes <= 1) return false;

    dist_route.param(Param(0, temp_num_routes - 1));

    // randomly select two different routes
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    int* route1 = temp_routes[r1];
    int* route2 = temp_routes[r2];
    int& length1 = temp_num_nodes_per_route[r1];
    int& length2 = temp_num_nodes_per_route[r2];
    int& loading1 = temp_demand_sum_per_route[r1];
    int& loading2 = temp_demand_sum_per_route[r2];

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
    // here we change it to sequentially traverse and try, until a feasible move position is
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

        temp_upper_cost += modified_cost - original_cost;

        has_moved = true;
        break;
    }


    if (has_moved) {
        clean_empty_temp_routes(r1, r2);
    }

    return has_moved;
}

bool LeaderSequential::two_opt_inter_sample_head_to_tail() {
    if (temp_num_routes <= 1) return false;

    dist_route.param(Param(0, temp_num_routes - 1));

    // randomly select two different routes
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    int* route1 = temp_routes[r1];
    int* route2 = temp_routes[r2];
    int& length1 = temp_num_nodes_per_route[r1];
    int& length2 = temp_num_nodes_per_route[r2];
    int& loading1 = temp_demand_sum_per_route[r1];
    int& loading2 = temp_demand_sum_per_route[r2];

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

        temp_upper_cost += modified_cost - original_cost;

        has_moved = true;
        break;
    }

    if (has_moved) {
        clean_empty_temp_routes(r1, r2);
    }

    return has_moved;
}

bool LeaderSequential::node_relocation_intra_sample() {
    if (temp_num_routes <= 0) return false;

    // randomly select the route
    dist_route.param(Param(0, temp_num_routes - 1));
    const int r = dist_route(random_engine);

    int* route = temp_routes[r]; // length includes both depots: route[0]=depot, route[length-1]=depot
    const int length = temp_num_nodes_per_route[r];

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

    temp_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::node_relocation_inter_sample() {
    if (temp_num_routes <= 1) return false;

    bool has_moved = false;

    // randomly select the route
    dist_route.param(Param(0, temp_num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    int* route1 = temp_routes[r1];
    int* route2 = temp_routes[r2];
    int& length1 = temp_num_nodes_per_route[r1];
    int& length2 = temp_num_nodes_per_route[r2];
    int& loading1 = temp_demand_sum_per_route[r1];
    int& loading2 = temp_demand_sum_per_route[r2];

    if (length1 < 3 || length2 < 3) return false;

    vector<int> possible_r1_idx;
    for (int i = 1; i < length1 - 1; ++i) {
        if (loading2 + instance->get_customer_demand_(route1[i]) <= instance->max_vehicle_capa_) {
            possible_r1_idx.push_back(i);
        }
    }
    if (possible_r1_idx.empty()) return false;
    dist_i.param(Param(0, static_cast<int>(possible_r1_idx.size()) - 1));
    const int i = possible_r1_idx[dist_i(random_engine)];

    for (int j = 0; j < length2 - 1; ++j) {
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

        temp_upper_cost += modified_cost - original_cost;

        has_moved = true;

        break;
    }

    if (has_moved) {
        clean_empty_temp_routes(r1, r2);
    }

    return has_moved;
}

bool LeaderSequential::node_swap_intra_sample() {
    if (temp_num_routes <= 0) return false;

    // randomly select the route
    dist_route.param(Param(0, temp_num_routes - 1));
    const int r = dist_route(random_engine);

    int* route = temp_routes[r]; // length includes both depots: route[0]=depot, route[length-1]=depot
    const int length = temp_num_nodes_per_route[r];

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
    temp_upper_cost += modified_cost - original_cost;

    return true;
}

bool LeaderSequential::node_swap_inter_sample() {
    if (temp_num_routes <= 1) return false;

    bool has_moved = false;

    // randomly select the route
    dist_route.param(Param(0, temp_num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2;
    do {
        r2 = dist_route(random_engine);
    } while (r1 == r2);

    int* route1 = temp_routes[r1];
    int* route2 = temp_routes[r2];
    int& length1 = temp_num_nodes_per_route[r1];
    int& length2 = temp_num_nodes_per_route[r2];
    int& loading1 = temp_demand_sum_per_route[r1];
    int& loading2 = temp_demand_sum_per_route[r2];

    if (length1 < 3 || length2 < 3) return false;

    dist_i.param(Param(1, length1 - 2));
    const int i = dist_i(random_engine);

    for (int j = 1; j < length2 - 1; ++j) {
        const int demand_I = instance->get_customer_demand_(route1[i]);
        const int demand_J = instance->get_customer_demand_(route2[j]);
        if (loading1 - demand_I + demand_J <= instance->max_vehicle_capa_ && loading2 - demand_J + demand_I <= instance->max_vehicle_capa_) {
            const double original_cost = instance->get_distance(route1[i - 1], route1[i]) +
                                         instance->get_distance(route1[i], route1[i + 1]) +
                                         instance->get_distance(route2[j - 1], route2[j]) +
                                         instance->get_distance(route2[j], route2[j + 1]);
            const double modified_cost = instance->get_distance(route1[i - 1], route2[j]) +
                                         instance->get_distance(route2[j], route1[i + 1]) +
                                         instance->get_distance(route2[j - 1], route1[i]) +
                                         instance->get_distance(route1[i], route2[j + 1]);

            swap(route1[i], route2[j]);
            loading1 = loading1 - demand_I + demand_J;
            loading2 = loading2 - demand_J + demand_I;
            temp_upper_cost += modified_cost - original_cost;

            has_moved = true;

            break;
        }
    }

    return has_moved;
}

bool LeaderSequential::node_relocation_inter_sample_to_empty_route() {
    if (temp_num_routes < 1) return false;

    dist_route.param(Param(0, temp_num_routes - 1));
    const int r1 = dist_route(random_engine);
    const int r2 = temp_num_routes; // empty route

    int* route1 = temp_routes[r1];
    int* route2 = temp_routes[r2];
    int& length1 = temp_num_nodes_per_route[r1];
    int& length2 = temp_num_nodes_per_route[r2];
    int& loading1 = temp_demand_sum_per_route[r1];
    int& loading2 = temp_demand_sum_per_route[r2];

    route2[0] = instance->depot_;
    route2[1] = instance->depot_;
    length2 = 2;        // 或者保持 0 但至少把 route2[0], route2[1]设对
    loading2 = 0;

    if (length1 < 4 || length2 != 0) return false; // make sure it won't generate empty route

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

    temp_upper_cost += modified_cost - original_cost;

    temp_num_routes++;

    return true;
}

void LeaderSequential::clean_empty_temp_routes(const int r1, const int r2) {
    auto remove_if_empty = [&](const int route) {
        if (temp_demand_sum_per_route[route] == 0 && temp_num_routes > 0) {
            const int last = temp_num_routes - 1;
            std::swap(temp_routes[route], temp_routes[last]);
            std::swap(temp_demand_sum_per_route[route], temp_demand_sum_per_route[last]);
            std::swap(temp_num_nodes_per_route[route], temp_num_nodes_per_route[last]);
            memset(temp_routes[last], 0, sizeof(int) * node_cap);
            temp_num_nodes_per_route[last] = 0;
            temp_num_routes--;
        }
    };

    if (temp_demand_sum_per_route[r1] == 0 || temp_demand_sum_per_route[r2] == 0) {
        const int empty_r = temp_demand_sum_per_route[r1] == 0 ? r1 : r2;
        remove_if_empty(empty_r);
    }

    // Clear unused routes beyond num_routes
    std::fill(temp_num_nodes_per_route + temp_num_routes, temp_num_nodes_per_route + route_cap, 0);
    std::fill(temp_demand_sum_per_route + temp_num_routes, temp_demand_sum_per_route + route_cap, 0);
}
