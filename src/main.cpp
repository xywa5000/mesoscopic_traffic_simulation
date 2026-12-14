#include "core/Config.hpp"
#include "core/NetworkLoader.hpp"
#include "core/SignalPlanner.hpp"
#include "sim/DemandGenerator.hpp"
#include "sim/Router.hpp"
#include "sim/Simulator.hpp"

#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>

int main(int argc, char* argv[]) {
    std::cout << "=== Mesoscopic Traffic Simulation Engine ===" << std::endl;
    std::cout << "Version: 0.1.0 (C++20)" << std::endl;

    if (argc < 2) {
        std::cerr << "Usage: meso_sim <config_file.yaml|json>" << std::endl;
        return 1;
    }

    const std::string config_path = argv[1];

    try {
        std::cout << "[1/5] Loading scenario config: " << config_path << std::endl;
        meso::ScenarioConfig cfg = meso::load_scenario_config(config_path);
        if (cfg.output.timestamp_dir) {
            const std::string base_ts_dir = meso::make_timestamped_output_dir(cfg.output.dir);
            std::string unique_dir = base_ts_dir;
            std::size_t suffix = 1;
            while (std::filesystem::exists(unique_dir)) {
                unique_dir = base_ts_dir + "_" + std::to_string(suffix++);
            }
            cfg.output.dir = std::move(unique_dir);
        }

        std::cout << "[2/5] Loading and validating network: " << cfg.inputs.network_path << std::endl;
        const meso::LoadedNetwork loaded =
            meso::NetworkLoader::load_from_file(cfg.inputs.network_path, cfg.physics);
        std::cout << "      Nodes: " << loaded.network.nodes.size()
                  << ", Edges: " << loaded.network.edges.size()
                  << ", Repaired lane turns: " << loaded.validation.repaired_lane_turns
                  << ", Warnings: " << loaded.validation.warnings.size() << std::endl;
        for (const auto& w : loaded.validation.warnings) {
            std::cout << "      [WARN] " << w << '\n';
        }

        std::cout << "[3/5] Planning traffic signals..." << std::endl;
        const meso::SignalPlanSet signal_plans =
            meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
        std::cout << "      Signalized intersections planned: " << signal_plans.plans.size()
                  << ", Warnings: " << signal_plans.warnings.size() << std::endl;
        for (const auto& w : signal_plans.warnings) {
            std::cout << "      [WARN] " << w << '\n';
        }

        std::cout << "[4/5] Initializing demand and router: " << cfg.inputs.demand_path << std::endl;
        meso::DemandGenerator demand = meso::DemandGenerator::from_file(loaded.network, cfg);
        std::cout << "      Active demand sources: " << demand.sources().size()
                  << ", Warnings: " << demand.warnings().size() << std::endl;
        for (const auto& w : demand.warnings()) {
            std::cout << "      [WARN] " << w << '\n';
        }

        auto router = meso::create_router(loaded.network, cfg.routing.algorithm);

        std::cout << "[5/5] Running simulation (duration=" << cfg.simulation.duration_sec
                  << "s, delta_t=" << cfg.simulation.delta_t_sec
                  << "s, seed=" << cfg.simulation.seed << ")..." << std::endl;

        meso::Simulator sim(loaded.network, signal_plans, cfg, std::move(demand), std::move(router));
        const meso::SimulationSummary sum = sim.run();

        std::cout << std::fixed << std::setprecision(2)
                  << "      Done in " << sim.last_cpu_time_sec() << "s CPU time.\n"
                  << "      Spawned: " << sum.total_spawned
                  << ", Arrived: " << sum.total_arrived
                  << ", In network: " << sum.in_network
                  << ", In source buffers: " << sum.in_source_buffers << '\n'
                  << "      Post-warmup arrived: " << sum.post_warmup_arrived
                  << ", Mean T_real: " << sum.mean_t_real_sec << "s"
                  << ", Mean T_theo: " << sum.mean_t_theoretical_sec << "s"
                  << ", Mean delay: " << sum.mean_delay_sec << "s" << std::endl;

        sim.metrics().export_outputs(
            loaded.network, cfg, sim.state(), sim.last_cpu_time_sec());
        std::cout << "      Exported outputs to: " << cfg.output.dir << std::endl;
    } catch (const std::exception& ex) {
        std::cerr << "[ERROR] " << ex.what() << std::endl;
        return 1;
    }

    return 0;
}
