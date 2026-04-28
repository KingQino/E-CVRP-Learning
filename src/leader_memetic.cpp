//
// Created by Codex on 28/04/2026.
//

#include "leader_memetic.hpp"

#include <numeric>

using RouteParam = std::uniform_int_distribution<int>::param_type;

LeaderMemetic::LeaderMemetic(std::mt19937& engine, Case* instance, Preprocessor* preprocessor)
    : Leader(engine, instance, preprocessor),
      dist_route(0, 0) {
    intra_ops = {
        &LeaderMemetic::move1_intra_impro,
        &LeaderMemetic::move2_intra_impro,
        &LeaderMemetic::move3_intra_impro,
        &LeaderMemetic::move4_intra_impro,
        &LeaderMemetic::move5_intra_impro,
        &LeaderMemetic::move6_intra_impro,
        &LeaderMemetic::move7_intra_impro
    };

    inter_ops = {
        &LeaderMemetic::move1_inter_impro,
        &LeaderMemetic::move2_inter_impro,
        &LeaderMemetic::move3_inter_impro,
        &LeaderMemetic::move4_inter_impro,
        &LeaderMemetic::move5_inter_impro,
        &LeaderMemetic::move6_inter_impro,
        &LeaderMemetic::move8_inter_impro,
        &LeaderMemetic::move9_inter_impro
    };

    std::iota(op_order.begin(), op_order.end(), 0);
}

bool LeaderMemetic::neighbourhood_explore(Individual* ind, const double& /*history_val*/) {
    load_individual(ind);

    std::shuffle(op_order.begin(), op_order.end(), random_engine);
    for (const int choice : op_order) {
        const bool has_moved = choice < kNumIntraOps
            ? perform_intra_move_random(intra_ops[choice])
            : perform_inter_move_random(inter_ops[choice - kNumIntraOps]);

        if (has_moved) {
            export_individual(ind);
            return true;
        }
    }

    return false;
}

bool LeaderMemetic::perform_intra_move_random(const IntraMoveFn fn) {
    if (num_routes < 1) return false;

    dist_route.param(RouteParam(0, num_routes - 1));
    const int route_idx = dist_route(random_engine);
    return (this->*fn)(routes[route_idx], num_nodes_per_route[route_idx], AcceptRule::Greedy);
}

bool LeaderMemetic::perform_inter_move_random(const InterMoveFn fn) {
    if (num_routes <= 1) return false;

    dist_route.param(RouteParam(0, num_routes - 1));
    const int r1 = dist_route(random_engine);
    int r2 = r1;
    while (r2 == r1) {
        r2 = dist_route(random_engine);
    }

    if (!(this->*fn)(routes[r1], routes[r2],
                     num_nodes_per_route[r1], num_nodes_per_route[r2],
                     demand_sum_per_route[r1], demand_sum_per_route[r2],
                     AcceptRule::Greedy)) {
        return false;
    }

    std::fill(routes[r1] + num_nodes_per_route[r1], routes[r1] + node_cap, 0);
    std::fill(routes[r2] + num_nodes_per_route[r2], routes[r2] + node_cap, 0);
    clean_empty_routes(r1, r2);
    return true;
}

void LeaderMemetic::clean_empty_routes(const int r1, const int r2) {
    auto remove_if_empty = [&](const int route) {
        if (demand_sum_per_route[route] == 0 && num_routes > 0) {
            const int last = num_routes - 1;
            std::swap(routes[route], routes[last]);
            std::swap(demand_sum_per_route[route], demand_sum_per_route[last]);
            std::swap(num_nodes_per_route[route], num_nodes_per_route[last]);
            std::memset(routes[last], 0, sizeof(int) * node_cap);
            num_nodes_per_route[last] = 0;
            num_routes--;
        }
    };

    if (demand_sum_per_route[r1] == 0 || demand_sum_per_route[r2] == 0) {
        remove_if_empty(demand_sum_per_route[r1] == 0 ? r1 : r2);
    }

    std::fill(num_nodes_per_route + num_routes, num_nodes_per_route + route_cap, 0);
    std::fill(demand_sum_per_route + num_routes, demand_sum_per_route + route_cap, 0);
}
