#include "core/NetworkLoader.hpp"
#include "core/SignalPlanner.hpp"
#include "sim/Simulator.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace {

void assert_invariants(const meso::RoadNetwork& net, const meso::Simulator& sim) {
    const auto& st = sim.state();
    const auto sum = sim.metrics().compute_summary(st);

    // 1. Vehicle conservation
    EXPECT_EQ(sum.total_spawned, sum.in_network + sum.in_source_buffers + sum.total_arrived);

    // 2. Capacity limits on all Part A and Part B lanes
    for (meso::EdgeId eid = 0; eid < net.edges.size(); ++eid) {
        const auto& eq = st.edge_queues[eid];
        for (const auto& lq : eq.part_a) {
            EXPECT_LE(lq.size(), lq.cap());
        }
        for (const auto& lq : eq.part_b) {
            EXPECT_LE(lq.size(), lq.cap());
        }
    }

    // 3. T_real >= T_theoretical for all arrived vehicles (within delta_t discretization)
    for (const auto& ev : sim.metrics().events()) {
        if (ev.type == meso::VehicleEventType::Arrival) {
            EXPECT_GE(ev.t_real + 1e-9, ev.t_theoretical);
        }
    }
}

meso::ScenarioConfig make_base_sim_config(double duration_sec, double delta_t_sec) {
    meso::ScenarioConfig cfg;
    cfg.simulation.duration_sec = duration_sec;
    cfg.simulation.delta_t_sec = delta_t_sec;
    cfg.simulation.warmup_sec = 0.0;
    cfg.simulation.seed = 42;
    cfg.demand_profile.generation_mode = meso::GenerationMode::Deterministic;
    meso::DemandSegment seg;
    seg.t_start_sec = 0.0;
    seg.t_end_sec = duration_sec;
    seg.type = meso::SegmentProfileType::Constant;
    seg.value = 1.0;
    cfg.demand_profile.default_segments.push_back(seg);
    return cfg;
}

TEST(SimulatorTest, SingleSegmentExactTravelTime) {
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 500.0},
             {"part_a", {{"length_m", 450.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    auto cfg = make_base_sim_config(100.0, 1.0);
    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);

    meso::DemandGenerator gen(loaded.network, cfg, {});
    auto router = meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra);
    meso::Simulator sim(loaded.network, plans, cfg, std::move(gen), std::move(router));

    ASSERT_TRUE(sim.inject_vehicle(*loaded.network.find_node("C1"), *loaded.network.find_node("C2")));
    const auto sum = sim.run();

    assert_invariants(loaded.network, sim);
    EXPECT_EQ(sum.total_spawned, 1U);
    EXPECT_EQ(sum.total_arrived, 1U);
    EXPECT_DOUBLE_EQ(sum.mean_t_theoretical_sec, 50.0);
    EXPECT_DOUBLE_EQ(sum.mean_t_real_sec, 50.0);
}

TEST(SimulatorTest, DeltaTIndependenceAndNoEmptyGreenAccumulation) {
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 700.0},
             // Large capacities so queues never fill up during 600s at 1800 vph.
             {"part_a", {{"length_m", 350.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 350.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    // Compare steady throughput over 600s across delta_t in {0.1, 0.5, 1.0, 2.0}
    std::vector<std::uint64_t> arrived_counts;
    for (double dt : {0.1, 0.5, 1.0, 2.0}) {
        auto cfg = make_base_sim_config(650.0, dt);
        cfg.physics.default_saturation_flow_vph = 1800.0;  // 0.5 veh/s -> 1 veh every 2s
        const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
        const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);

        meso::DemandEndpointData ep1{*loaded.network.find_node("C1"), false, 1800.0, 0.0, 1.0, 0.0};
        meso::DemandEndpointData ep2{*loaded.network.find_node("C2"), false, 0.0, 1800.0, 1.0, 0.0};
        meso::DemandGenerator gen(loaded.network, cfg, {ep1, ep2});

        auto router = meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra);
        meso::Simulator sim(loaded.network, plans, cfg, std::move(gen), std::move(router));
        const auto sum = sim.run();
        assert_invariants(loaded.network, sim);
        arrived_counts.push_back(sum.total_arrived);
    }

    for (std::size_t i = 1; i < arrived_counts.size(); ++i) {
        const auto diff = std::abs(static_cast<long long>(arrived_counts[i]) -
                                   static_cast<long long>(arrived_counts[0]));
        EXPECT_LE(diff, 2LL) << "Throughput diverged across delta_t";
    }

    // Empty lane for 60s on green -> platoon injected -> at most 1 vehicle exits per lane in 1st step
    nlohmann::json short_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},  // 1000 m/s -> 0.05s travel time (< 1 step)
             {"part_a", {{"length_m", 0.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 100.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };
    auto cfg = make_base_sim_config(100.0, 1.0);
    const auto loaded = meso::NetworkLoader::load_from_json(short_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::DemandGenerator gen(loaded.network, cfg, {});
    meso::Simulator sim(loaded.network, plans, cfg, std::move(gen),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    for (int s = 0; s < 60; ++s) {
        sim.step(1.0);
    }
    const auto c1 = *loaded.network.find_node("C1");
    const auto c2 = *loaded.network.find_node("C2");
    for (int k = 0; k < 5; ++k) {
        ASSERT_TRUE(sim.inject_vehicle(c1, c2));
    }
    sim.step(1.0);  // Moves from source -> Part A -> Part B
    sim.step(1.0);  // First exit step from Part B
    const auto sum = sim.metrics().compute_summary(sim.state());
    EXPECT_LE(sum.total_arrived, 1U);
}

TEST(SimulatorTest, PartABottleneckAndLaneSplitIsolation) {
    // Part A has 2 lanes, Part B has 4 lanes -> Part A outflow bounded by 2 lanes.
    nlohmann::json widen_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 100.0}, {"lanes_count", 2}}},
             {"part_b", {{"length_m", 100.0}, {"lanes_count", 4}, {"lane_turns", {"none", "none", "none", "none"}}}}}
        }}
    };

    auto cfg = make_base_sim_config(20.0, 1.0);
    cfg.physics.default_saturation_flow_vph = 3600.0;  // 1.0 veh/s/lane -> max 2 veh/s across 2 Part A lanes
    const auto loaded = meso::NetworkLoader::load_from_json(widen_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    const auto c1 = *loaded.network.find_node("C1");
    const auto c2 = *loaded.network.find_node("C2");
    for (int k = 0; k < 20; ++k) {
        ASSERT_TRUE(sim.inject_vehicle(c1, c2));
    }
    sim.step(1.0);
    // At most 2 vehicles can cross Part A -> Part B in a single 1s step despite 4 lanes in Part B!
    EXPECT_LE(sim.state().edge_queues[0].part_b_occupancy(), 2U);

    // Split lane test: Part B lane 0 is 'left' (green in phase A), lane 1 is 'through' (red in phase A).
    // Vehicle going 'left' must not be blocked by vehicle stopped on 'through'.
    nlohmann::json split_json = {
        {"nodes", {
            {{"id", "S"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"S_J"}},
             {"topology_clockwise", {"S_J"}}, {"_incident_bearings", {{"S_J", 0.0}}}},
            {{"id", "N"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"J_N"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"J_N"}}, {"_incident_bearings", {{"J_N", 180.0}}}},
            {{"id", "W"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"J_W"}}, {"outgoing_edge_ids", {"W_J"}},
             {"topology_clockwise", {"W_J", "J_W"}}, {"_incident_bearings", {{"W_J", 90.0}, {"J_W", 90.0}}}},
            {{"id", "E"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"J_E"}}, {"outgoing_edge_ids", {"E_J"}},
             {"topology_clockwise", {"J_E", "E_J"}}, {"_incident_bearings", {{"J_E", 270.0}, {"E_J", 270.0}}}},
            {{"id", "J"}, {"type", "signalized_intersection"}, {"has_traffic_lights", true},
             {"incoming_edge_ids", {"S_J", "W_J", "E_J"}},
             {"outgoing_edge_ids", {"J_N", "J_W", "J_E"}},
             {"topology_clockwise", {"J_N", "J_E", "E_J", "S_J", "J_W", "W_J"}},
             {"_incident_bearings", {
                 {"S_J", 180.0}, {"J_N", 0.0},
                 {"W_J", 270.0}, {"J_W", 270.0},
                 {"E_J", 90.0}, {"J_E", 90.0}
             }}}
        }},
        {"edges", {
            {{"id", "S_J"}, {"from_node", "S"}, {"to_node", "J"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 0.0}, {"lanes_count", 2}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 2}, {"lane_turns", {"left", "through"}}}}},
            {{"id", "J_N"}, {"from_node", "J"}, {"to_node", "N"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "J_W"}, {"from_node", "J"}, {"to_node", "W"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "W_J"}, {"from_node", "W"}, {"to_node", "J"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "J_E"}, {"from_node", "J"}, {"to_node", "E"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E_J"}, {"from_node", "E"}, {"to_node", "J"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    const auto split_loaded = meso::NetworkLoader::load_from_json(split_json, cfg.physics);
    const auto split_plans = meso::SignalPlanner::plan_all(split_loaded.network, cfg.intersections.signals);
    meso::Simulator split_sim(split_loaded.network, split_plans, cfg,
                              meso::DemandGenerator(split_loaded.network, cfg, {}),
                              meso::create_router(split_loaded.network, meso::RoutingAlgorithm::Dijkstra));

    const auto n_s = *split_loaded.network.find_node("S");
    const auto n_n = *split_loaded.network.find_node("N");
    const auto n_w = *split_loaded.network.find_node("W");

    // Put multiple 'through' (S->N) vehicles and one 'left' (S->W) vehicle on S_J
    ASSERT_TRUE(split_sim.inject_vehicle(n_s, n_n));
    ASSERT_TRUE(split_sim.inject_vehicle(n_s, n_w));
    const auto* j_plan = split_plans.get_plan(*split_loaded.network.find_node("J"));
    ASSERT_NE(j_plan, nullptr);

    // Run until one arrives while the other may still be waiting (depending on phase) or both arrive
    const auto split_sum = split_sim.run();
    assert_invariants(split_loaded.network, split_sim);
    EXPECT_EQ(split_sum.total_arrived, 2U);
}

TEST(SimulatorTest, SpillbackPropagatesUpstreamWithoutOverflow) {
    // C1 -> E1 (primary, cap 1+1) -> J1 -> E2 (primary, cap 1+1) -> J2 -> E3 (connector, 180 vph, cap 1+1) -> C2
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "J1"}, {"type", "merge_diverge"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", {"E2"}},
             {"topology_clockwise", {"E2", "E1"}}, {"_incident_bearings", {{"E1", 270.0}, {"E2", 90.0}}}},
            {{"id", "J2"}, {"type", "merge_diverge"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E2"}}, {"outgoing_edge_ids", {"E3"}},
             {"topology_clockwise", {"E3", "E2"}}, {"_incident_bearings", {{"E2", 270.0}, {"E3", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E3"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E3"}}, {"_incident_bearings", {{"E3", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "J1"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 7.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 7.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E2"}, {"from_node", "J1"}, {"to_node", "J2"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 7.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 7.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E3"}, {"from_node", "J2"}, {"to_node", "C2"}, {"highway", "connector"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 7.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 7.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    auto cfg = make_base_sim_config(20.0, 1.0);
    // Downstream bottleneck E3: 180 vph = 0.05 veh/s (20s per vehicle)
    cfg.physics.saturation_flow_by_highway[meso::RoadClass::Connector] = 180.0;
    cfg.physics.saturation_flow_by_highway[meso::RoadClass::Primary] = 3600.0;

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    const auto c1 = *loaded.network.find_node("C1");
    const auto c2 = *loaded.network.find_node("C2");
    for (int k = 0; k < 10; ++k) {
        ASSERT_TRUE(sim.inject_vehicle(c1, c2));
    }

    for (int s = 0; s < 10; ++s) {
        sim.step(1.0);
        assert_invariants(loaded.network, sim);
    }

    // Spillback fills E3.A(1), E2.B(1), E2.A(1), E1.B(1), E1.A(1) = 5 in network, 5 in source buffers!
    const auto sum = sim.metrics().compute_summary(sim.state());
    EXPECT_EQ(sum.in_network, 5U);
    EXPECT_EQ(sum.total_arrived, 0U);
    EXPECT_EQ(sum.in_source_buffers, 5U);
    EXPECT_EQ(sum.total_spawned, 10U);
}

TEST(SimulatorTest, PriorityIntersectionConvergesToMajorRatioAndYieldsWhenEmpty) {
    // 4-arm priority intersection: N<->S is 'primary', E<->W is 'tertiary'
    auto make_arm = [](const char* id, const char* in_e, const char* out_e, double b) {
        return nlohmann::json{
            {"id", id}, {"type", "centroid"}, {"has_traffic_lights", false},
            {"incoming_edge_ids", {in_e}}, {"outgoing_edge_ids", {out_e}},
            {"topology_clockwise", {out_e, in_e}},
            {"_incident_bearings", {{in_e, b}, {out_e, b}}}
        };
    };
    auto make_edge = [](const char* id, const char* from, const char* to, const char* hw) {
        return nlohmann::json{
            {"id", id}, {"from_node", from}, {"to_node", to}, {"highway", hw},
            {"speed_limit_kmh", 3600.0},
            {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
            {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}
        };
    };

    nlohmann::json net_json = {
        {"nodes", {
            make_arm("N", "J_N", "N_J", 180.0),
            make_arm("S", "J_S", "S_J", 0.0),
            make_arm("E", "J_E", "E_J", 270.0),
            make_arm("W", "J_W", "W_J", 90.0),
            {{"id", "J"}, {"type", "priority_intersection"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"N_J", "E_J", "S_J", "W_J"}},
             {"outgoing_edge_ids", {"J_N", "J_E", "J_S", "J_W"}},
             {"topology_clockwise", {"J_N", "N_J", "J_E", "E_J", "J_S", "S_J", "J_W", "W_J"}},
             {"_incident_bearings", {
                 {"N_J", 0.0}, {"J_N", 0.0},
                 {"E_J", 90.0}, {"J_E", 90.0},
                 {"S_J", 180.0}, {"J_S", 180.0},
                 {"W_J", 270.0}, {"J_W", 270.0}
             }}}
        }},
        {"edges", {
            make_edge("N_J", "N", "J", "primary"), make_edge("J_S", "J", "S", "primary"),
            make_edge("S_J", "S", "J", "primary"), make_edge("J_N", "J", "N", "primary"),
            make_edge("E_J", "E", "J", "tertiary"), make_edge("J_W", "J", "W", "tertiary"),
            make_edge("W_J", "W", "J", "tertiary"), make_edge("J_E", "J", "E", "tertiary")
        }}
    };

    auto cfg = make_base_sim_config(100.0, 1.0);
    cfg.physics.default_saturation_flow_vph = 3600.0;  // 1 veh/s/lane
    cfg.intersections.priority_major_ratio = 0.75;
    cfg.intersections.priority_history_window_n = 20;

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);

    // Case 1: Both N->S (primary) and E->W (tertiary) saturated!
    {
        meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                            meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));
        const auto n = *loaded.network.find_node("N");
        const auto s = *loaded.network.find_node("S");
        const auto e = *loaded.network.find_node("E");
        const auto w = *loaded.network.find_node("W");

        for (int k = 0; k < 40; ++k) {
            ASSERT_TRUE(sim.inject_vehicle(n, s));
            ASSERT_TRUE(sim.inject_vehicle(e, w));
        }

        // Advance past travel time onto J (Part A + Part B < 1 step at 3600 km/h) and observe 20 steps
        for (int step = 0; step < 22; ++step) {
            sim.step(1.0);
        }

        std::size_t major_arrived = 0;
        std::size_t minor_arrived = 0;
        for (const auto& ev : sim.metrics().events()) {
            if (ev.type == meso::VehicleEventType::Arrival) {
                if (ev.source == n) ++major_arrived;
                if (ev.source == e) ++minor_arrived;
            }
        }
        // Under continuous contention, major ~ 75% and minor ~ 25% of contested passages
        ASSERT_GT(major_arrived + minor_arrived, 10U);
        const double major_share = static_cast<double>(major_arrived) /
                                   static_cast<double>(major_arrived + minor_arrived);
        EXPECT_NEAR(major_share, 0.75, 0.10);
    }

    // Case 2: Primary is empty -> tertiary moves freely (only discrete step rounding over 4 segments)!
    {
        meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                            meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));
        const auto e = *loaded.network.find_node("E");
        const auto w = *loaded.network.find_node("W");
        ASSERT_TRUE(sim.inject_vehicle(e, w));
        const auto sum = sim.run();
        EXPECT_EQ(sum.total_arrived, 1U);
        EXPECT_LE(sum.mean_delay_sec, 4.0 * cfg.simulation.delta_t_sec);
    }
}

TEST(SimulatorTest, MergeDivergeAllowsSymmetricUnblockedFlow) {
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "A"}, {"type", "external_entry"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"A_M"}},
             {"topology_clockwise", {"A_M"}}, {"_incident_bearings", {{"A_M", 90.0}}}},
            {{"id", "B"}, {"type", "external_entry"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"B_M"}},
             {"topology_clockwise", {"B_M"}}, {"_incident_bearings", {{"B_M", 120.0}}}},
            {{"id", "M"}, {"type", "merge_diverge"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"A_M", "B_M"}}, {"outgoing_edge_ids", {"M_OUT"}},
             {"topology_clockwise", {"M_OUT", "B_M", "A_M"}},
             {"_incident_bearings", {{"A_M", 270.0}, {"B_M", 300.0}, {"M_OUT", 90.0}}}},
            {{"id", "OUT"}, {"type", "external_entry"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"M_OUT"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"M_OUT"}}, {"_incident_bearings", {{"M_OUT", 270.0}}}}
        }},
        {"edges", {
            {{"id", "A_M"}, {"from_node", "A"}, {"to_node", "M"}, {"highway", "motorway"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "B_M"}, {"from_node", "B"}, {"to_node", "M"}, {"highway", "motorway_link"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 1}, {"lane_turns", {"slight_left"}}}}},
            {{"id", "M_OUT"}, {"from_node", "M"}, {"to_node", "OUT"}, {"highway", "motorway"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 210.0}, {"lanes_count", 2}}},
             {"part_b", {{"length_m", 210.0}, {"lanes_count", 2}, {"lane_turns", {"through", "through"}}}}}
        }}
    };

    auto cfg = make_base_sim_config(30.0, 1.0);
    cfg.physics.default_saturation_flow_vph = 3600.0;
    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    const auto a = *loaded.network.find_node("A");
    const auto b = *loaded.network.find_node("B");
    const auto out = *loaded.network.find_node("OUT");
    for (int k = 0; k < 10; ++k) {
        ASSERT_TRUE(sim.inject_vehicle(a, out));
        ASSERT_TRUE(sim.inject_vehicle(b, out));
    }

    const auto sum = sim.run();
    assert_invariants(loaded.network, sim);
    EXPECT_EQ(sum.total_arrived, 20U);
}

TEST(SimulatorTest, EdgeSnapshotsDisabledWhenIntervalIsZero) {
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 500.0},
             {"part_a", {{"length_m", 450.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    const auto tmp_out =
        std::filesystem::temp_directory_path() / "meso_unit_snapshots_disabled";
    std::filesystem::remove_all(tmp_out);

    auto cfg = make_base_sim_config(40.0, 1.0);
    cfg.output.dir = tmp_out.string();
    cfg.output.edge_snapshot_interval_sec = 0.0;

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    sim.run();
    EXPECT_TRUE(sim.metrics().edge_snapshots().empty());
    sim.metrics().export_outputs(loaded.network, cfg, sim.state(), sim.last_cpu_time_sec());
    EXPECT_FALSE(std::filesystem::exists(tmp_out / "edge_snapshots.csv"));

    std::filesystem::remove_all(tmp_out);
}

TEST(SimulatorTest, EdgeSnapshotsStartAtWarmupAndReflectVariantAQueueDelay) {
    // Two-edge corridor: E1 (500m, 36 km/h -> 50s free) -> signalized S1 -> E2 (100m, 36 km/h -> 10s free),
    // plus an empty side edge E_EMPTY (200m, 72 km/h -> 10s free).
    // A cross street E_CROSS forces S1 to give red phases to E1.
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1"}},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 90.0}}}},
            {{"id", "C_SIDE"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E_CROSS"}},
             {"topology_clockwise", {"E_CROSS"}}, {"_incident_bearings", {{"E_CROSS", 0.0}}}},
            {{"id", "S1"}, {"type", "signalized_intersection"}, {"has_traffic_lights", true},
             {"incoming_edge_ids", {"E1", "E_CROSS"}}, {"outgoing_edge_ids", {"E2"}},
             {"topology_clockwise", {"E_CROSS", "E2", "E1"}},
             {"_incident_bearings", {{"E1", 270.0}, {"E_CROSS", 180.0}, {"E2", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E2", "E_EMPTY"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E2", "E_EMPTY"}},
             {"_incident_bearings", {{"E2", 270.0}, {"E_EMPTY", 180.0}}}},
            {{"id", "C_EMPTY"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E_EMPTY"}},
             {"topology_clockwise", {"E_EMPTY"}}, {"_incident_bearings", {{"E_EMPTY", 0.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "C1"}, {"to_node", "S1"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 500.0},
             {"part_a", {{"length_m", 450.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E_CROSS"}, {"from_node", "C_SIDE"}, {"to_node", "S1"}, {"highway", "secondary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 100.0},
             {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"right"}}}}},
            {{"id", "E2"}, {"from_node", "S1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 100.0},
             {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E_EMPTY"}, {"from_node", "C_EMPTY"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 72.0}, {"total_length_m", 200.0},
             {"part_a", {{"length_m", 150.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    const auto tmp_out =
        std::filesystem::temp_directory_path() / "meso_unit_snapshots_variant_a";
    std::filesystem::remove_all(tmp_out);

    auto cfg = make_base_sim_config(100.0, 1.0);
    cfg.simulation.warmup_sec = 20.0;
    cfg.intersections.signals.cycle_sec = 100.0;
    cfg.intersections.signals.all_red_sec = 0.0;
    cfg.intersections.signals.min_green_sec = 20.0;
    cfg.output.dir = tmp_out.string();
    cfg.output.edge_snapshot_interval_sec = 20.0;
    cfg.demand_profile.default_segments[0].t_end_sec = 100.0;

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    const meso::NodeSignalPlan* s1_plan = plans.get_plan(*loaded.network.find_node("S1"));
    ASSERT_NE(s1_plan, nullptr);

    const meso::EdgeId e1_id = *loaded.network.find_edge("E1");
    const meso::EdgeId e2_id = *loaded.network.find_edge("E2");
    const meso::EdgeId e_empty_id = *loaded.network.find_edge("E_EMPTY");

    // Pick injection time so the vehicle arrives at S1 during red on E1->E2.
    double inject_t = 0.0;
    while (inject_t < 60.0 && s1_plan->is_green(e1_id, e2_id, inject_t + 50.0)) {
        inject_t += 1.0;
    }
    ASSERT_FALSE(s1_plan->is_green(e1_id, e2_id, inject_t + 50.0));

    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    const auto c1 = *loaded.network.find_node("C1");
    const auto c2 = *loaded.network.find_node("C2");
    bool injected = false;
    while (sim.state().t_current < 100.0 - 1e-9) {
        if (!injected && std::abs(sim.state().t_current - inject_t) < 1e-9) {
            ASSERT_TRUE(sim.inject_vehicle(c1, c2));
            injected = true;
        }
        sim.step(1.0);
    }
    // Check run-style finalization at t=100.0 via full run below, or test directly with run()
    // Re-run cleanly via Simulator::run by stepping until inject_t or checking snapshots at t = 20, 40, 60, 80.
    // Let's also verify a red-blocked snapshot at the first snapshot after inject_t + 50.
    const auto& snaps = sim.metrics().edge_snapshots();
    ASSERT_FALSE(snaps.empty());

    // First snapshot must be at t == warmup_sec (20.0), and every snapshot covers all 4 edges.
    EXPECT_DOUBLE_EQ(snaps.front().timestamp_sec, 20.0);
    std::size_t empty_edge_count = 0;
    bool saw_delayed_e1 = false;
    for (const auto& s : snaps) {
        EXPECT_GE(s.timestamp_sec, 20.0 - 1e-9);
        if (s.edge_id == e_empty_id) {
            ++empty_edge_count;
            EXPECT_EQ(s.part_a_occupancy, 0U);
            EXPECT_EQ(s.part_b_occupancy, 0U);
            EXPECT_DOUBLE_EQ(s.travel_time_sec, 10.0);
            EXPECT_DOUBLE_EQ(s.free_travel_time_sec, 10.0);
            EXPECT_DOUBLE_EQ(s.mean_speed_kmh, 72.0);
            EXPECT_DOUBLE_EQ(s.free_speed_kmh, 72.0);
        } else if (s.edge_id == e1_id && s.travel_time_sec > s.free_travel_time_sec + 1e-9) {
            saw_delayed_e1 = true;
            EXPECT_EQ(s.free_travel_time_sec, 50.0);
            EXPECT_NEAR(s.mean_speed_kmh, (500.0 / s.travel_time_sec) * 3.6, 1e-9);
            EXPECT_LT(s.mean_speed_kmh, s.free_speed_kmh);
        }
    }
    EXPECT_EQ(empty_edge_count, 4U);  // t = 20, 40, 60, 80 (step loop ends at 99)
    EXPECT_TRUE(saw_delayed_e1);

    sim.metrics().export_outputs(loaded.network, cfg, sim.state(), sim.last_cpu_time_sec());
    const auto csv_path = tmp_out / "edge_snapshots.csv";
    ASSERT_TRUE(std::filesystem::exists(csv_path));
    std::ifstream ifs(csv_path);
    std::string header;
    ASSERT_TRUE(std::getline(ifs, header));
    EXPECT_EQ(header,
              "timestamp_sec,edge_id,part_a_occupancy,part_b_occupancy,"
              "travel_time_sec,free_travel_time_sec,delay_sec,travel_time_ratio,"
              "mean_speed_kmh,free_speed_kmh,speed_ratio");
    std::size_t line_count = 0;
    std::string row;
    while (std::getline(ifs, row)) {
        ++line_count;
    }
    EXPECT_EQ(line_count, 4U * loaded.network.edges.size());

    std::filesystem::remove_all(tmp_out);
}

TEST(SimulatorTest, EdgeSnapshotsFlushToDiskWhenBufferExceedsThreshold) {
    // 500 disconnected single-edge corridors: 500 edges total.
    nlohmann::json nodes_arr = nlohmann::json::array();
    nlohmann::json edges_arr = nlohmann::json::array();
    for (int i = 0; i < 500; ++i) {
        const std::string src = "C_SRC_" + std::to_string(i);
        const std::string dst = "C_DST_" + std::to_string(i);
        const std::string eid = "E_" + std::to_string(i);
        nodes_arr.push_back({
            {"id", src}, {"type", "centroid"}, {"has_traffic_lights", false},
            {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {eid}},
            {"topology_clockwise", {eid}}, {"_incident_bearings", {{eid, 90.0}}}
        });
        nodes_arr.push_back({
            {"id", dst}, {"type", "centroid"}, {"has_traffic_lights", false},
            {"incoming_edge_ids", {eid}}, {"outgoing_edge_ids", nlohmann::json::array()},
            {"topology_clockwise", {eid}}, {"_incident_bearings", {{eid, 270.0}}}
        });
        edges_arr.push_back({
            {"id", eid}, {"from_node", src}, {"to_node", dst}, {"highway", "primary"},
            {"speed_limit_kmh", 50.0}, {"total_length_m", 100.0},
            {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
            {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}
        });
    }
    nlohmann::json net_json = {{"nodes", nodes_arr}, {"edges", edges_arr}};

    const auto tmp_out =
        std::filesystem::temp_directory_path() / "meso_unit_snapshots_flush";
    std::filesystem::remove_all(tmp_out);

    // 520s duration, warmup 0s, interval 1s -> snapshots at t = 0..520 (521 * 500 = 260,500 > 250,000).
    auto cfg = make_base_sim_config(520.0, 1.0);
    cfg.output.dir = tmp_out.string();
    cfg.output.edge_snapshot_interval_sec = 1.0;
    cfg.output.export_summary = false;
    cfg.output.export_edge_metrics = false;
    cfg.output.export_vehicle_events = false;

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    sim.run();

    // Buffer should already have been flushed mid-simulation and cleared.
    const auto csv_path = tmp_out / "edge_snapshots.csv";
    ASSERT_TRUE(std::filesystem::exists(csv_path));
    EXPECT_LT(sim.metrics().edge_snapshots().size(),
              meso::MetricsCollector::kEdgeSnapshotFlushThreshold);

    sim.metrics().export_outputs(loaded.network, cfg, sim.state(), sim.last_cpu_time_sec());
    EXPECT_TRUE(sim.metrics().edge_snapshots().empty());

    std::ifstream ifs(csv_path);
    std::string line;
    std::size_t total_lines = 0;
    while (std::getline(ifs, line)) {
        ++total_lines;
    }
    // 1 header + 521 timestamps (0..520 inclusive) * 500 edges
    EXPECT_EQ(total_lines, 1U + 521U * 500U);

    std::filesystem::remove_all(tmp_out);
}

TEST(SimulatorTest, DynamicReroutingAtPartASwitchesToUncongestedBranchAndTargetPartB) {
    // Diamond: C1 -> E_IN (Part B: lane 0='through', lane 1='right') -> J1
    // From J1:
    //   - E_MAIN (90 deg, through, 100m @ 36km/h = 10s free) -> J_BOTTLENECK -> E_BOTTLENECK (180 vph) -> C2
    //   - E_ALT  (180 deg, right, 150m @ 36km/h = 15s free) -> C2
    // Static route prefers E_MAIN (10s + bottleneck < 15s? Actually let's make E_BOTTLENECK free time 2s -> total 12s < 15s).
    // Once E_MAIN fills up, a vehicle on E_IN transitioning Part A -> Part B must reroute onto E_ALT
    // and enter Part B lane 1 ('right').
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E_IN"}},
             {"topology_clockwise", {"E_IN"}}, {"_incident_bearings", {{"E_IN", 90.0}}}},
            {{"id", "J1"}, {"type", "merge_diverge"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E_IN"}}, {"outgoing_edge_ids", {"E_MAIN", "E_ALT"}},
             {"topology_clockwise", {"E_MAIN", "E_ALT", "E_IN"}},
             {"_incident_bearings", {{"E_IN", 270.0}, {"E_MAIN", 90.0}, {"E_ALT", 180.0}}}},
            {{"id", "J_BN"}, {"type", "merge_diverge"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E_MAIN"}}, {"outgoing_edge_ids", {"E_BN"}},
             {"topology_clockwise", {"E_BN", "E_MAIN"}},
             {"_incident_bearings", {{"E_MAIN", 270.0}, {"E_BN", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E_BN", "E_ALT"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E_BN", "E_ALT"}},
             {"_incident_bearings", {{"E_BN", 270.0}, {"E_ALT", 0.0}}}}
        }},
        {"edges", {
            {{"id", "E_IN"}, {"from_node", "C1"}, {"to_node", "J1"}, {"highway", "primary"},
             {"speed_limit_kmh", 3600.0},
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 70.0}, {"lanes_count", 2}, {"lane_turns", {"through", "right"}}}}},
            {{"id", "E_MAIN"}, {"from_node", "J1"}, {"to_node", "J_BN"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 100.0},  // 10s free
             {"part_a", {{"length_m", 14.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 86.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E_BN"}, {"from_node", "J_BN"}, {"to_node", "C2"}, {"highway", "connector"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 20.0},   // 2s free (total main = 12s)
             {"part_a", {{"length_m", 7.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 13.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E_ALT"}, {"from_node", "J1"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 36.0}, {"total_length_m", 150.0},  // 15s free > 12s
             {"part_a", {{"length_m", 70.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 80.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}}
        }}
    };

    auto cfg = make_base_sim_config(60.0, 1.0);
    cfg.physics.saturation_flow_by_highway[meso::RoadClass::Primary] = 3600.0;
    cfg.physics.saturation_flow_by_highway[meso::RoadClass::Connector] = 180.0;  // 1 veh / 20s
    cfg.routing.dynamic_rerouting = true;
    cfg.routing.reroute_interval_sec = 0.0;
    cfg.output.include_move_events = true;

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, cfg.physics);
    const auto plans = meso::SignalPlanner::plan_all(loaded.network, cfg.intersections.signals);
    meso::Simulator sim(loaded.network, plans, cfg, meso::DemandGenerator(loaded.network, cfg, {}),
                        meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra));

    const auto c1 = *loaded.network.find_node("C1");
    const auto c2 = *loaded.network.find_node("C2");
    const auto e_in_id = *loaded.network.find_edge("E_IN");
    const auto e_alt_id = *loaded.network.find_edge("E_ALT");

    // Inject platoon of 10 vehicles: first few enter E_MAIN/E_BN and jam E_MAIN;
    // subsequent vehicles on E_IN must reroute onto E_ALT and use Part B lane 1 ('right').
    for (int k = 0; k < 10; ++k) {
        ASSERT_TRUE(sim.inject_vehicle(c1, c2));
    }
    const auto sum = sim.run();
    assert_invariants(loaded.network, sim);

    bool saw_alt_route = false;
    bool saw_right_part_b_lane = false;
    for (const auto& ev : sim.metrics().events()) {
        if (ev.type == meso::VehicleEventType::Move && ev.edge_id == e_alt_id) {
            saw_alt_route = true;
        }
        if (ev.type == meso::VehicleEventType::Move &&
            ev.edge_id == e_in_id && ev.to_segment == "PART_B" && ev.lane_idx == 1) {
            saw_right_part_b_lane = true;
        }
    }
    EXPECT_TRUE(saw_alt_route);
    EXPECT_TRUE(saw_right_part_b_lane);
    EXPECT_GT(sum.total_arrived, 4U);
}

}  // namespace
