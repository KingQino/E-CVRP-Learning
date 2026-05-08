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

TEST(CommandLineTest, WarnsThatBasinHistoryBiasIsIgnored) {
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
        "-alg", "BasinSearch",
        "-basin_hist_bias", "5.0",
    };
    constexpr int argc = std::size(argv);

    CommandLine cmd(argc, const_cast<char**>(argv));
    Parameters params;

    ::testing::internal::CaptureStdout();
    ::testing::internal::CaptureStderr();
    cmd.parse_parameters(params);
    ::testing::internal::GetCapturedStdout();
    const std::string err = ::testing::internal::GetCapturedStderr();

    EXPECT_NE(err.find("-basin_hist_bias is ignored"), std::string::npos);
}

TEST(CommandLineTest, LegacyCbmaAliasFallsBackToLahcWithWarning) {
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
        "-alg", "cbma",
    };
    constexpr int argc = std::size(argv);

    CommandLine cmd(argc, const_cast<char**>(argv));
    Parameters params;

    ::testing::internal::CaptureStdout();
    ::testing::internal::CaptureStderr();
    cmd.parse_parameters(params);
    ::testing::internal::GetCapturedStdout();
    const std::string err = ::testing::internal::GetCapturedStderr();

    EXPECT_EQ(params.algorithm, Algorithm::LAHC);
    EXPECT_NE(err.find("Unknown algorithm 'cbma'"), std::string::npos);
}
