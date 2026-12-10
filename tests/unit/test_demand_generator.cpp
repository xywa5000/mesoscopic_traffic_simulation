#include "core/Config.hpp"
#include "core/NetworkLoader.hpp"
#include "sim/DemandGenerator.hpp"

#include <gtest/gtest.h>

#include <filesystem>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

TEST(DemandGeneratorTest, DeterministicReproducibilityAndProfiles) {
    const auto old_cwd = std::filesystem::current_path();
    std::filesystem::current_path(source_dir());
    struct CwdGuard {
        std::filesystem::path old;
        ~CwdGuard() { std::filesystem::current_path(old); }
    } guard{old_cwd};

    const auto cfg = meso::load_scenario_config("experiments/base_scenarios/default_config.yaml");
    const auto loaded = meso::NetworkLoader::load_from_file(cfg.inputs.network_path, cfg.physics);

    auto gen1 = meso::DemandGenerator::from_file(loaded.network, cfg);
    auto gen2 = meso::DemandGenerator::from_file(loaded.network, cfg);

    EXPECT_FALSE(gen1.sources().empty());

    // Profile at t=0 (linear from 0.5 to 1.3 over 0..900s) -> 0.5; at t=900 (sinusoidal baseline 1.3) -> 1.3
    EXPECT_NEAR(gen1.evaluate_multiplier(0.0, true), 0.5, 1e-9);
    EXPECT_NEAR(gen1.evaluate_multiplier(450.0, true), 0.9, 1e-9);
    EXPECT_NEAR(gen1.evaluate_multiplier(900.0, true), 1.3, 1e-9);

    std::mt19937_64 rng1(cfg.simulation.seed);
    std::mt19937_64 rng2(cfg.simulation.seed);

    for (int step = 0; step < 30; ++step) {
        const double t = step * cfg.simulation.delta_t_sec;
        const auto s1 = gen1.step_generate(t, cfg.simulation.delta_t_sec, rng1);
        const auto s2 = gen2.step_generate(t, cfg.simulation.delta_t_sec, rng2);
        ASSERT_EQ(s1.size(), s2.size());
        for (std::size_t i = 0; i < s1.size(); ++i) {
            EXPECT_EQ(s1[i].source, s2[i].source);
            EXPECT_EQ(s1[i].target, s2[i].target);
        }
    }
}

TEST(DemandGeneratorTest, DeterministicModeMatchesExactRate) {
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 0.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 180.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "C2"}, {"highway", "connector"},
             {"speed_limit_kmh", 30.0}, {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}}
        }}
    };
    const auto loaded = meso::NetworkLoader::load_from_json(net_json, meso::PhysicsConfig{});
    meso::ScenarioConfig cfg;
    cfg.simulation.duration_sec = 60.0;
    cfg.simulation.delta_t_sec = 1.0;
    cfg.demand_profile.generation_mode = meso::GenerationMode::Deterministic;
    meso::DemandSegment seg;
    seg.t_start_sec = 0.0;
    seg.t_end_sec = 60.0;
    seg.type = meso::SegmentProfileType::Constant;
    seg.value = 1.0;
    cfg.demand_profile.default_segments.push_back(seg);

    meso::DemandEndpointData ep1{*loaded.network.find_node("C1"), false, 1800.0, 0.0, 1.0, 0.0};
    meso::DemandEndpointData ep2{*loaded.network.find_node("C2"), false, 0.0, 1800.0, 1.0, 0.0};

    meso::DemandGenerator gen(loaded.network, cfg, {ep1, ep2});
    std::mt19937_64 rng(123);
    std::size_t total = 0;
    for (int s = 0; s < 60; ++s) {
        total += gen.step_generate(static_cast<double>(s), 1.0, rng).size();
    }
    // 1800 veh/h for 60s = exact 30 vehicles
    EXPECT_EQ(total, 30U);
}

}  // namespace
