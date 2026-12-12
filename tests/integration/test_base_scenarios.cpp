#include "core/Config.hpp"
#include "core/NetworkLoader.hpp"
#include "core/SignalPlanner.hpp"
#include "sim/DemandGenerator.hpp"
#include "sim/Router.hpp"
#include "sim/Simulator.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <string>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

class BaseScenarioRegressionTest : public ::testing::TestWithParam<std::string> {};

TEST_P(BaseScenarioRegressionTest, RunsCleanlyAndSatisfiesInvariants) {
    const std::string scenario_name = GetParam();

    const auto old_cwd = std::filesystem::current_path();
    std::filesystem::current_path(source_dir());
    struct CwdGuard {
        std::filesystem::path old;
        ~CwdGuard() { std::filesystem::current_path(old); }
    } guard{old_cwd};

    const auto cfg_path =
        std::filesystem::path("experiments") / "base_scenarios" / scenario_name / "config.yaml";
    meso::ScenarioConfig cfg = meso::load_scenario_config(cfg_path.string());

    const auto tmp_out =
        std::filesystem::temp_directory_path() / ("meso_reg_" + scenario_name);
    std::filesystem::remove_all(tmp_out);
    cfg.output.dir = tmp_out.string();

    const auto loaded =
        meso::NetworkLoader::load_from_file(cfg.inputs.network_path, cfg.physics);
    ASSERT_TRUE(loaded.validation.ok());
    EXPECT_EQ(loaded.network.repaired_lane_turn_count, 0U);

    const auto signal_plans =
        meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    EXPECT_TRUE(signal_plans.warnings.empty());

    auto demand = meso::DemandGenerator::from_file(loaded.network, cfg);
    EXPECT_TRUE(demand.warnings().empty());
    EXPECT_FALSE(demand.sources().empty());

    auto router = meso::create_router(loaded.network, cfg.routing.algorithm);
    meso::Simulator sim(loaded.network, signal_plans, cfg, std::move(demand), std::move(router));
    const auto sum = sim.run();

    // Conservation & activity checks
    EXPECT_GT(sum.total_spawned, 0U);
    EXPECT_GT(sum.total_arrived, 0U);
    EXPECT_EQ(sum.total_spawned, sum.in_network + sum.in_source_buffers + sum.total_arrived);

    // Capacity invariants
    for (meso::EdgeId eid = 0; eid < loaded.network.edges.size(); ++eid) {
        const auto& eq = sim.state().edge_queues[eid];
        for (const auto& lq : eq.part_a) {
            EXPECT_LE(lq.size(), lq.cap());
        }
        for (const auto& lq : eq.part_b) {
            EXPECT_LE(lq.size(), lq.cap());
        }
    }

    // Path & travel-time invariants + full MOVE event recording
    bool saw_move = false;
    for (const auto& v : sim.state().vehicles) {
        if (!v.active) continue;
        for (std::size_t i = 0; i + 1 < v.path.size(); ++i) {
            const meso::NodeId mid = loaded.network.edges[v.path[i]].to_node;
            EXPECT_NE(loaded.network.nodes[mid].type, meso::NodeType::Centroid);
        }
    }
    for (const auto& ev : sim.metrics().events()) {
        if (ev.type == meso::VehicleEventType::Arrival) {
            EXPECT_GE(ev.t_real + 1e-9, ev.t_theoretical);
        } else if (ev.type == meso::VehicleEventType::Move) {
            saw_move = true;
        }
    }
    EXPECT_TRUE(saw_move);

    sim.metrics().export_outputs(loaded.network, cfg, sim.state(), sim.last_cpu_time_sec());
    EXPECT_TRUE(std::filesystem::exists(tmp_out / "summary.json"));
    EXPECT_TRUE(std::filesystem::exists(tmp_out / "edge_metrics.csv"));
    EXPECT_TRUE(std::filesystem::exists(tmp_out / "vehicle_events.csv"));

    std::filesystem::remove_all(tmp_out);
}

INSTANTIATE_TEST_SUITE_P(
    BaseScenarios,
    BaseScenarioRegressionTest,
    ::testing::Values(
        std::string("01_straight_road"),
        std::string("02_four_way_intersection"),
        std::string("03_three_t_junctions")
    )
);

}  // namespace
