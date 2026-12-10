#include "core/Config.hpp"
#include "core/NetworkLoader.hpp"
#include "core/SignalPlanner.hpp"
#include "sim/DemandGenerator.hpp"
#include "sim/Router.hpp"
#include "sim/Simulator.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

std::string read_file_text(const std::filesystem::path& p) {
    std::ifstream ifs(p);
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

TEST(WroclawIntegrationTest, FullNetworkSmokeInvariantsAndDeterminism) {
    const auto old_cwd = std::filesystem::current_path();
    std::filesystem::current_path(source_dir());
    struct CwdGuard {
        std::filesystem::path old;
        ~CwdGuard() { std::filesystem::current_path(old); }
    } guard{old_cwd};

    meso::ScenarioConfig cfg =
        meso::load_scenario_config("experiments/base_scenarios/default_config.yaml");

    const auto tmp_base = std::filesystem::temp_directory_path() / "meso_wroclaw_integration";
    std::filesystem::remove_all(tmp_base);
    const auto out_dir_1 = tmp_base / "run1";
    const auto out_dir_2 = tmp_base / "run2";

    const auto loaded =
        meso::NetworkLoader::load_from_file(cfg.inputs.network_path, cfg.physics);
    ASSERT_TRUE(loaded.validation.ok());
    const auto signal_plans =
        meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);

    auto run_once = [&](const std::filesystem::path& out_dir) {
        auto run_cfg = cfg;
        run_cfg.output.dir = out_dir.string();
        run_cfg.output.include_move_events = false;

        auto demand = meso::DemandGenerator::from_file(loaded.network, run_cfg);
        auto router = meso::create_router(loaded.network, run_cfg.routing.algorithm);
        meso::Simulator sim(loaded.network, signal_plans, run_cfg, std::move(demand), std::move(router));
        const auto sum = sim.run();

        // Invariant 1: Vehicle conservation
        EXPECT_EQ(sum.total_spawned, sum.in_network + sum.in_source_buffers + sum.total_arrived);
        EXPECT_GT(sum.total_spawned, 1000U);
        EXPECT_GT(sum.total_arrived, 500U);

        // Invariant 2: Lane queue capacities
        for (meso::EdgeId eid = 0; eid < loaded.network.edges.size(); ++eid) {
            const auto& eq = sim.state().edge_queues[eid];
            for (const auto& lq : eq.part_a) {
                EXPECT_LE(lq.size(), lq.cap());
            }
            for (const auto& lq : eq.part_b) {
                EXPECT_LE(lq.size(), lq.cap());
            }
        }

        // Invariant 3 & 4: No intermediate centroid transit & T_real >= T_theoretical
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
            }
        }

        sim.metrics().export_outputs(loaded.network, run_cfg, sim.state(), 0.0);
        return sum;
    };

    const auto sum1 = run_once(out_dir_1);
    const auto sum2 = run_once(out_dir_2);

    // Invariant 5: Determinism for identical seed
    EXPECT_EQ(sum1.total_spawned, sum2.total_spawned);
    EXPECT_EQ(sum1.total_arrived, sum2.total_arrived);
    EXPECT_EQ(sum1.in_network, sum2.in_network);
    EXPECT_EQ(sum1.in_source_buffers, sum2.in_source_buffers);
    EXPECT_DOUBLE_EQ(sum1.mean_t_real_sec, sum2.mean_t_real_sec);
    EXPECT_DOUBLE_EQ(sum1.mean_t_theoretical_sec, sum2.mean_t_theoretical_sec);
    EXPECT_DOUBLE_EQ(sum1.mean_delay_sec, sum2.mean_delay_sec);

    EXPECT_TRUE(std::filesystem::exists(out_dir_1 / "summary.json"));
    EXPECT_TRUE(std::filesystem::exists(out_dir_1 / "edge_metrics.csv"));
    EXPECT_TRUE(std::filesystem::exists(out_dir_1 / "vehicle_events.csv"));

    EXPECT_EQ(read_file_text(out_dir_1 / "summary.json"),
              read_file_text(out_dir_2 / "summary.json"));
    EXPECT_EQ(read_file_text(out_dir_1 / "edge_metrics.csv"),
              read_file_text(out_dir_2 / "edge_metrics.csv"));

    std::filesystem::remove_all(tmp_base);
}

}  // namespace
