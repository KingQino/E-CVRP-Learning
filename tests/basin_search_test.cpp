//
// Created by Codex on 24/04/2026.
//

#include "gtest/gtest.h"
#include "basin_search.hpp"

#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <vector>

namespace fs = std::filesystem;

namespace {

Parameters make_basin_params() {
    Parameters params;
    params.algorithm = Algorithm::BASINSEARCH;
    params.enable_logging = false;
    params.enable_final_refinement = false;
    params.stop_criteria = 0;
    params.seed = 7;

    // Keep the dedicated tests fast while still exercising both stages.
    params.history_length = 8;
    params.max_attempts = 5;
    params.basin_idle_limit = 2;
    params.basin_num_candidates = 3;
    params.basin_min_destroy_abs = 2;
    params.basin_max_destroy_abs = 4;
    params.basin_min_destroy_ratio = 0.10;
    params.basin_max_destroy_ratio = 0.20;
    return params;
}

void expect_valid_customer_assignment(const Individual& ind, const Case& instance) {
    std::vector<int> visit_count(instance.num_customer_ + 1, 0);

    for (int route_idx = 0; route_idx < ind.num_routes; ++route_idx) {
        ASSERT_GE(ind.num_nodes_per_route[route_idx], 2);
        EXPECT_EQ(ind.routes[route_idx][0], instance.depot_);
        EXPECT_EQ(ind.routes[route_idx][ind.num_nodes_per_route[route_idx] - 1], instance.depot_);

        for (int pos = 1; pos < ind.num_nodes_per_route[route_idx] - 1; ++pos) {
            const int node = ind.routes[route_idx][pos];
            if (node >= 1 && node <= instance.num_customer_) {
                ++visit_count[node];
            }
        }
    }

    for (int customer = 1; customer <= instance.num_customer_; ++customer) {
        EXPECT_EQ(visit_count[customer], 1) << "Customer " << customer << " should appear exactly once";
    }
}

} // namespace

class BasinSearchTest : public ::testing::Test {
protected:
    void SetUp() override {
        const fs::path data_path = fs::path(__FILE__).parent_path().parent_path() / "data";
        instance = std::make_unique<Case>(data_path.string(), "E-n29-k4-s7.evrp");
    }

    std::unique_ptr<Preprocessor> make_preprocessor(const Parameters& params, const double max_evals = 4000.0) {
        auto prep = std::make_unique<Preprocessor>(*instance, params);
        prep->max_evals_ = max_evals;
        return prep;
    }

    std::unique_ptr<Case> instance;
};

TEST_F(BasinSearchTest, InitializeHeuristicSeedsCurrentSolutionWithoutAdvancingCycle) {
    const Parameters params = make_basin_params();
    auto preprocessor = make_preprocessor(params);
    BasinSearch search(params.seed, instance.get(), preprocessor.get());

    search.initialize_heuristic();

    EXPECT_EQ(search.cycle_idx, 0);
    EXPECT_EQ(search.guided_restart_count, 0);
    EXPECT_EQ(search.random_restart_count, 1);
    EXPECT_GT(search.current->num_routes, 0);
    EXPECT_TRUE(std::isfinite(search.current->upper_cost));
    EXPECT_DOUBLE_EQ(search.global_best_upper->upper_cost, std::numeric_limits<double>::max());
    EXPECT_DOUBLE_EQ(search.global_best_lower->lower_cost, std::numeric_limits<double>::max());
    expect_valid_customer_assignment(*search.current, *instance);
}

TEST_F(BasinSearchTest, RestartHeuristicFallsBackToRandomWithoutLowerIncumbent) {
    const Parameters params = make_basin_params();
    auto preprocessor = make_preprocessor(params);
    BasinSearch search(params.seed, instance.get(), preprocessor.get());

    search.initialize_heuristic();
    instance->evals_ = 0.0;
    search.restart_heuristic();

    EXPECT_EQ(search.cycle_idx, 1);
    EXPECT_EQ(search.guided_restart_count, 0);
    EXPECT_EQ(search.random_restart_count, 2);
    EXPECT_GT(search.current->num_routes, 0);
    EXPECT_TRUE(std::isfinite(search.current->upper_cost));
    EXPECT_LE(search.global_best_upper->upper_cost, search.current->upper_cost + EPSILON);
    EXPECT_DOUBLE_EQ(search.global_best_lower->lower_cost, std::numeric_limits<double>::max());
    expect_valid_customer_assignment(*search.current, *instance);
}

TEST_F(BasinSearchTest, RestartHeuristicIgnoresLowerIncumbentAndStillUsesRandomSeed) {
    const Parameters params = make_basin_params();
    auto preprocessor = make_preprocessor(params);
    BasinSearch search(params.seed, instance.get(), preprocessor.get());

    search.initialize_heuristic();
    *search.global_best_lower = *search.current;
    search.global_best_lower->lower_cost = search.current->upper_cost + 123.0;

    instance->evals_ = 0.0;
    search.restart_heuristic();

    EXPECT_EQ(search.cycle_idx, 1);
    EXPECT_EQ(search.guided_restart_count, 0);
    EXPECT_EQ(search.random_restart_count, 2);
    EXPECT_DOUBLE_EQ(search.current->lower_cost, std::numeric_limits<double>::max());
    expect_valid_customer_assignment(*search.current, *instance);
}

TEST_F(BasinSearchTest, BootstrapCycleSkipsAlnsAndBuildsFiniteUpperIncumbent) {
    const Parameters params = make_basin_params();
    auto preprocessor = make_preprocessor(params, 2500.0);
    BasinSearch search(params.seed, instance.get(), preprocessor.get());

    search.initialize_heuristic();
    const double seed_upper = search.current->upper_cost;
    instance->evals_ = 0.0;

    search.run_bootstrap_cycle();

    EXPECT_EQ(search.cycle_idx, 0);
    EXPECT_EQ(search.random_restart_count, 1);
    EXPECT_EQ(search.alns_total_iters, 0);
    EXPECT_GT(search.lahc_total_iters, 0);
    EXPECT_TRUE(std::isfinite(search.global_best_upper->upper_cost));
    EXPECT_LE(search.global_best_upper->upper_cost, seed_upper + EPSILON);
    EXPECT_LE(search.global_best_upper->upper_cost, search.current->upper_cost + EPSILON);
    expect_valid_customer_assignment(*search.current, *instance);
}

TEST_F(BasinSearchTest, RunFinalizesFromUpperIncumbentWhenFollowerNeverTriggers) {
    Parameters params = make_basin_params();
    params.enable_final_refinement = true;
    params.low_opt_trigger_margin = 0.0;

    auto preprocessor = make_preprocessor(params, 4000.0);
    BasinSearch search(params.seed, instance.get(), preprocessor.get());

    const double final_cost = search.run();

    EXPECT_TRUE(std::isfinite(final_cost));
    EXPECT_GT(final_cost, 0.0);
    EXPECT_GT(search.global_best_lower->num_routes, 0);
    EXPECT_LT(search.global_best_lower->lower_cost, std::numeric_limits<double>::max() / 4.0);
    expect_valid_customer_assignment(*search.global_best_lower, *instance);
}

TEST_F(BasinSearchTest, NoLahcVariantEvaluatesBilevelCandidatesWithoutLahcIterations) {
    Parameters params = make_basin_params();
    params.algorithm = Algorithm::BASINSEARCHNOLAHC;
    params.enable_final_refinement = false;

    auto preprocessor = make_preprocessor(params, 4000.0);
    BasinSearch search(params.seed, instance.get(), preprocessor.get());

    const double final_cost = search.run();

    EXPECT_TRUE(std::isfinite(final_cost));
    EXPECT_GT(final_cost, 0.0);
    EXPECT_EQ(search.lahc_total_iters, 0);
    EXPECT_GT(search.alns_total_iters, 0);
    EXPECT_LT(search.global_best_lower->lower_cost, std::numeric_limits<double>::max() / 4.0);
    expect_valid_customer_assignment(*search.global_best_lower, *instance);
}
