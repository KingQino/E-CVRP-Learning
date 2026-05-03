//
// Created by Codex on 28/04/2026.
//

#include "gtest/gtest.h"
#include "bma.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <vector>

namespace fs = std::filesystem;

namespace {

Parameters make_bma_params() {
    Parameters params;
    params.algorithm = Algorithm::BMA;
    params.enable_logging = false;
    params.enable_final_refinement = false;
    params.stop_criteria = 0;
    params.seed = 13;
    params.max_attempts = 4;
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

class BmaTest : public ::testing::Test {
protected:
    void SetUp() override {
        const fs::path data_path = fs::path(__FILE__).parent_path().parent_path() / "data";
        instance = std::make_unique<Case>(data_path.string(), "E-n29-k4-s7.evrp");
    }

    std::unique_ptr<Preprocessor> make_preprocessor(const Parameters& params, const double max_evals = 15'000.0) {
        auto prep = std::make_unique<Preprocessor>(*instance, params);
        prep->max_evals_ = max_evals;
        return prep;
    }

    std::unique_ptr<Case> instance;
};

TEST_F(BmaTest, RunBuildsFiniteUpperAndLowerIncumbents) {
    const Parameters params = make_bma_params();
    auto preprocessor = make_preprocessor(params, 15'000.0);
    Bma search(params.seed, instance.get(), preprocessor.get());

    const double final_cost = search.run();

    EXPECT_GT(search.population.size(), 0);
    EXPECT_GE(search.local_search_calls, 1);
    EXPECT_TRUE(std::isfinite(final_cost));
    EXPECT_TRUE(std::isfinite(search.global_best_upper->upper_cost));
    EXPECT_TRUE(std::isfinite(search.global_best_lower->lower_cost));
    EXPECT_LE(search.global_best_upper->upper_cost, search.global_best_lower->upper_cost + 1e6);
    expect_valid_customer_assignment(*search.global_best_upper, *instance);
}

TEST_F(BmaTest, BmaUsesReducedRouteCapacitySetting) {
    const Parameters params = make_bma_params();
    auto preprocessor = make_preprocessor(params, 5'000.0);
    Bma search(params.seed, instance.get(), preprocessor.get());

    search.initialize_heuristic();

    ASSERT_FALSE(search.population.empty());
    EXPECT_EQ(preprocessor->route_cap_, 3 * instance->num_vehicle_);
    EXPECT_EQ(search.global_best_upper->route_cap, preprocessor->route_cap_);
    EXPECT_EQ(search.global_best_lower->route_cap, preprocessor->route_cap_);

    for (const auto& ind : search.population) {
        EXPECT_EQ(ind->route_cap, preprocessor->route_cap_);
        EXPECT_EQ(ind->node_cap, preprocessor->node_cap_);
    }
}

TEST_F(BmaTest, LoggingOutputsDiagnosticColumnsAndProfileFields) {
    Parameters params = make_bma_params();
    params.enable_logging = true;
    const fs::path stats_root = fs::temp_directory_path() / "bma_logging_diagnostics_test";
    fs::remove_all(stats_root);
    params.k_stats_path = stats_root.string();

    auto preprocessor = make_preprocessor(params, 8'000.0);
    Bma search(params.seed, instance.get(), preprocessor.get());

    const double final_cost = search.run();
    EXPECT_TRUE(std::isfinite(final_cost));

    const fs::path output_dir = stats_root / "BMA" / instance->instance_name_ / std::to_string(params.seed);
    const fs::path evol_path = output_dir / ("evols." + instance->instance_name_ + ".csv");
    const fs::path profile_path = output_dir / ("profile." + instance->instance_name_ + ".txt");

    ASSERT_TRUE(fs::exists(evol_path));
    ASSERT_TRUE(fs::exists(profile_path));

    std::ifstream evol_file(evol_path);
    std::string evol_header;
    ASSERT_TRUE(static_cast<bool>(std::getline(evol_file, evol_header)));
    EXPECT_NE(evol_header.find("unique_chromosomes"), std::string::npos);
    EXPECT_NE(evol_header.find("light_offspring_improved_ratio"), std::string::npos);
    EXPECT_NE(evol_header.find("topk_run_refine_rel_gap_avg"), std::string::npos);

    std::ifstream profile_file(profile_path);
    std::stringstream profile_buffer;
    profile_buffer << profile_file.rdbuf();
    const std::string profile_text = profile_buffer.str();
    EXPECT_NE(profile_text.find("avg_unique_chromosome_ratio="), std::string::npos);
    EXPECT_NE(profile_text.find("avg_light_offspring_improved_ratio="), std::string::npos);
    EXPECT_NE(profile_text.find("avg_topk_run_refine_rel_gap="), std::string::npos);
    EXPECT_NE(profile_text.find("last_topk_run_refine_gap_avg="), std::string::npos);

    fs::remove_all(stats_root);
}
