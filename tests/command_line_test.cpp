//
// Created by Yinghao Qin on 08/06/2025.
//

#include "gtest/gtest.h"
#include "command_line.hpp"

#include <filesystem>

namespace fs = std::filesystem;

TEST(CommandLineTest, ParseParametersPathOutput) {
    fs::path fake_executable = fs::current_path() / "Tests";
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::current_path() / "Run";
    }
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::path(__FILE__).parent_path().parent_path() / "build-debug" / "Tests";
    }
    ASSERT_TRUE(fs::exists(fake_executable));

    const std::string fake_exe_str = fake_executable.string();

    const char* argv[] = {
        fake_exe_str.c_str(),  // argv[0]
        "-alg", "BasinSearch",
        "-ins", "large.evrp",
        "-log", "1",
        "-stp", "0",
        "-mth", "0",
        "-basin_start_dev", "0.05",
        "-basin_decay", "0.97",
        "-basin_idle", "40",
        "-basin_guided_prob", "0.65",
    };
    constexpr int argc = std::size(argv);

    CommandLine cmd(argc, const_cast<char**>(argv));
    Parameters params;

    ::testing::internal::CaptureStdout();
    cmd.parse_parameters(params);
    std::string output = ::testing::internal::GetCapturedStdout();

    EXPECT_EQ(params.algorithm, Algorithm::BASINSEARCH);
    EXPECT_EQ(params.instance, "large.evrp");
    EXPECT_TRUE(params.enable_logging);
    EXPECT_EQ(params.stop_criteria, 0);
    EXPECT_FALSE(params.enable_multithreading);
    EXPECT_DOUBLE_EQ(params.basin_start_deviation, 0.05);
    EXPECT_DOUBLE_EQ(params.basin_decay, 0.97);
    EXPECT_EQ(params.basin_idle_limit, 40);
    EXPECT_DOUBLE_EQ(params.basin_guided_restart_probability, 0.65);

    EXPECT_TRUE(output.find("[INFO] Default data path:") != std::string::npos);
    EXPECT_TRUE(output.find("[INFO] Default stats path:") != std::string::npos);
}

TEST(CommandLineTest, ParseTwoStageAlnsAlgorithmAlias) {
    fs::path fake_executable = fs::current_path() / "Tests";
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::current_path() / "Run";
    }
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::path(__FILE__).parent_path().parent_path() / "build-debug" / "Tests";
    }
    ASSERT_TRUE(fs::exists(fake_executable));

    const std::string fake_exe_str = fake_executable.string();

    const char* argv[] = {
        fake_exe_str.c_str(),
        "-alg", "two_stage_alns",
        "-ins", "E-n29-k4-s7.evrp",
    };
    constexpr int argc = std::size(argv);

    CommandLine cmd(argc, const_cast<char**>(argv));
    Parameters params;
    ::testing::internal::CaptureStdout();
    cmd.parse_parameters(params);
    ::testing::internal::GetCapturedStdout();

    EXPECT_EQ(params.algorithm, Algorithm::TWOSTAGEALNS);
}

TEST(CommandLineTest, ParseBmaAlgorithmAlias) {
    fs::path fake_executable = fs::current_path() / "Tests";
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::current_path() / "Run";
    }
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::path(__FILE__).parent_path().parent_path() / "build-debug" / "Tests";
    }
    ASSERT_TRUE(fs::exists(fake_executable));

    const std::string fake_exe_str = fake_executable.string();

    const char* argv[] = {
        fake_exe_str.c_str(),
        "-alg", "bma",
        "-ins", "E-n29-k4-s7.evrp",
    };
    constexpr int argc = std::size(argv);

    CommandLine cmd(argc, const_cast<char**>(argv));
    Parameters params;
    ::testing::internal::CaptureStdout();
    cmd.parse_parameters(params);
    ::testing::internal::GetCapturedStdout();

    EXPECT_EQ(params.algorithm, Algorithm::BMA);
}

TEST(CommandLineTest, ParseBmaTuningParameters) {
    fs::path fake_executable = fs::current_path() / "Tests";
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::current_path() / "Run";
    }
    if (!fs::exists(fake_executable)) {
        fake_executable = fs::path(__FILE__).parent_path().parent_path() / "build-debug" / "Tests";
    }
    ASSERT_TRUE(fs::exists(fake_executable));

    const std::string fake_exe_str = fake_executable.string();

    const char* argv[] = {
        fake_exe_str.c_str(),
        "-alg", "bma",
        "-bma_pop", "64",
        "-bma_elite", "0.25",
        "-bma_survive", "0.15",
        "-bma_imm", "0.30",
        "-bma_elite_imm", "0.55",
        "-bma_mut", "0.18",
        "-bma_cov", "2.25",
        "-bma_deep", "0.40",
        "-bma_idle_min", "6",
        "-bma_idle_max", "28",
        "-low_margin", "1.02",
    };
    constexpr int argc = std::size(argv);

    CommandLine cmd(argc, const_cast<char**>(argv));
    Parameters params;
    ::testing::internal::CaptureStdout();
    cmd.parse_parameters(params);
    ::testing::internal::GetCapturedStdout();

    EXPECT_EQ(params.algorithm, Algorithm::BMA);
    EXPECT_EQ(params.bma_population_size, 64);
    EXPECT_DOUBLE_EQ(params.bma_elite_ratio, 0.25);
    EXPECT_DOUBLE_EQ(params.bma_survival_ratio, 0.15);
    EXPECT_DOUBLE_EQ(params.bma_immigrant_ratio, 0.30);
    EXPECT_DOUBLE_EQ(params.bma_elite_immigrant_ratio, 0.55);
    EXPECT_DOUBLE_EQ(params.bma_mutation_rate, 0.18);
    EXPECT_DOUBLE_EQ(params.bma_local_search_coverage_factor, 2.25);
    EXPECT_DOUBLE_EQ(params.bma_deep_intensify_ratio, 0.40);
    EXPECT_EQ(params.bma_local_search_idle_min, 6);
    EXPECT_EQ(params.bma_local_search_idle_max, 28);
    EXPECT_DOUBLE_EQ(params.low_opt_trigger_margin, 1.02);
}
