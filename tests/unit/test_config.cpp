#include "core/Config.hpp"

#include <gtest/gtest.h>

#include <ctime>
#include <filesystem>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

TEST(ConfigTest, LoadsDefaultConfigYaml) {
    const auto cfg_path = source_dir() / "experiments" / "base_scenarios" / "default_config.yaml";
    // Run from source root so relative input paths resolve cleanly.
    const auto old_cwd = std::filesystem::current_path();
    std::filesystem::current_path(source_dir());
    struct CwdGuard {
        std::filesystem::path old;
        ~CwdGuard() { std::filesystem::current_path(old); }
    } guard{old_cwd};

    const meso::ScenarioConfig cfg = meso::load_scenario_config(cfg_path.string());

    EXPECT_DOUBLE_EQ(cfg.simulation.delta_t_sec, 1.0);
    EXPECT_DOUBLE_EQ(cfg.simulation.duration_sec, 3600.0);
    EXPECT_DOUBLE_EQ(cfg.simulation.warmup_sec, 300.0);
    EXPECT_EQ(cfg.simulation.seed, 42U);

    EXPECT_DOUBLE_EQ(cfg.physics.effective_vehicle_length_m, 7.0);
    EXPECT_EQ(cfg.physics.min_lane_capacity, 1);
    EXPECT_DOUBLE_EQ(cfg.physics.saturation_flow_vph(meso::RoadClass::Motorway), 2100.0);
    EXPECT_DOUBLE_EQ(cfg.physics.saturation_flow_vph(meso::RoadClass::Residential), 1800.0);

    EXPECT_EQ(cfg.demand_distribution.mode, meso::DemandDistributionMode::Gravity);
    EXPECT_EQ(cfg.demand_profile.generation_mode, meso::GenerationMode::Poisson);
    EXPECT_EQ(cfg.demand_profile.default_segments.size(), 3U);

    EXPECT_EQ(cfg.routing.algorithm, meso::RoutingAlgorithm::Dijkstra);
    EXPECT_FALSE(cfg.routing.allow_centroid_transit);

    EXPECT_DOUBLE_EQ(cfg.intersections.priority_major_ratio, 0.75);
    EXPECT_EQ(cfg.intersections.priority_history_window_n, 20);
    EXPECT_DOUBLE_EQ(cfg.intersections.signals.cycle_sec, 90.0);

    EXPECT_DOUBLE_EQ(cfg.output.edge_snapshot_interval_sec, 0.0);
    EXPECT_TRUE(cfg.output.timestamp_dir);
}

TEST(ConfigTest, RejectsInvalidValidationRules) {
    meso::ScenarioConfig cfg;
    cfg.inputs.network_path = "net.json";
    cfg.inputs.demand_path = "demand.yaml";
    meso::DemandSegment seg;
    seg.t_start_sec = 0.0;
    seg.t_end_sec = 3600.0;
    seg.type = meso::SegmentProfileType::Constant;
    seg.value = 1.0;
    cfg.demand_profile.default_segments.push_back(seg);

    EXPECT_NO_THROW(meso::validate_scenario_config(cfg, false));

    auto bad_warmup = cfg;
    bad_warmup.simulation.warmup_sec = 3600.0;
    EXPECT_THROW(meso::validate_scenario_config(bad_warmup, false), std::runtime_error);

    auto bad_gap = cfg;
    bad_gap.demand_profile.default_segments[0].t_end_sec = 1800.0;
    EXPECT_THROW(meso::validate_scenario_config(bad_gap, false), std::runtime_error);

    auto bad_centroid = cfg;
    bad_centroid.routing.allow_centroid_transit = true;
    EXPECT_THROW(meso::validate_scenario_config(bad_centroid, false), std::runtime_error);

    auto good_snapshot = cfg;
    good_snapshot.output.edge_snapshot_interval_sec = 15.0;
    EXPECT_NO_THROW(meso::validate_scenario_config(good_snapshot, false));

    auto bad_snapshot = cfg;
    bad_snapshot.output.edge_snapshot_interval_sec = -1.0;
    EXPECT_THROW(meso::validate_scenario_config(bad_snapshot, false), std::runtime_error);
}

TEST(ConfigTest, FormatsTimestampedOutputDir) {
    std::tm tm_val{};
    tm_val.tm_year = 2026 - 1900;
    tm_val.tm_mon = 12 - 1;
    tm_val.tm_mday = 14;
    tm_val.tm_hour = 22;
    tm_val.tm_min = 58;
    tm_val.tm_sec = 59;
    tm_val.tm_isdst = -1;
    const std::time_t ts = std::mktime(&tm_val);
    ASSERT_NE(ts, static_cast<std::time_t>(-1));

    EXPECT_EQ(
        std::filesystem::path(meso::make_timestamped_output_dir("data/outputs/base_01_straight_road", ts)),
        std::filesystem::path("data/outputs/2026-12-14_22-58-59_base_01_straight_road"));
    EXPECT_EQ(
        std::filesystem::path(meso::make_timestamped_output_dir("data/outputs/base_01_straight_road/", ts)),
        std::filesystem::path("data/outputs/2026-12-14_22-58-59_base_01_straight_road"));
    EXPECT_EQ(
        meso::make_timestamped_output_dir("baseline_run", ts),
        "2026-12-14_22-58-59_baseline_run");
    EXPECT_EQ(
        meso::make_timestamped_output_dir(".", ts),
        "2026-12-14_22-58-59");
    EXPECT_EQ(
        meso::make_timestamped_output_dir("", ts),
        "2026-12-14_22-58-59");
}

}  // namespace
