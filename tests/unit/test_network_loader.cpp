#include "core/NetworkLoader.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

TEST(NetworkLoaderTest, ClassifiesTurnDirectionsFromOutwardBearings) {
    // Approach edge lies to the South (radial bearing 180 -> vehicle travels North = 0 deg).
    EXPECT_EQ(meso::NetworkLoader::classify_turn(180.0, 0.0), meso::TurnDirection::Through);
    EXPECT_EQ(meso::NetworkLoader::classify_turn(180.0, 90.0), meso::TurnDirection::Right);
    EXPECT_EQ(meso::NetworkLoader::classify_turn(180.0, 270.0), meso::TurnDirection::Left);
    EXPECT_EQ(meso::NetworkLoader::classify_turn(180.0, 40.0), meso::TurnDirection::SlightRight);
    EXPECT_EQ(meso::NetworkLoader::classify_turn(180.0, 320.0), meso::TurnDirection::SlightLeft);
    EXPECT_EQ(meso::NetworkLoader::classify_turn(180.0, 180.0), meso::TurnDirection::Reverse);
}

TEST(NetworkLoaderTest, RepairsMissingLaneTurnsOnSyntheticTJunction) {
    nlohmann::json net_json = {
        {"metadata", {{"network_name", "toy_t"}}},
        {"nodes", {
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E_IN"}},
             {"topology_clockwise", {"E_IN"}}, {"_incident_bearings", {{"E_IN", 0.0}}}},
            {{"id", "J1"}, {"type", "priority_intersection"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E_IN"}}, {"outgoing_edge_ids", {"E_LEFT", "E_RIGHT"}},
             {"topology_clockwise", {"E_RIGHT", "E_IN", "E_LEFT"}},
             {"_incident_bearings", {{"E_IN", 180.0}, {"E_LEFT", 270.0}, {"E_RIGHT", 90.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E_LEFT"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E_LEFT"}}, {"_incident_bearings", {{"E_LEFT", 90.0}}}},
            {{"id", "C3"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E_RIGHT"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E_RIGHT"}}, {"_incident_bearings", {{"E_RIGHT", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E_IN"}, {"from_node", "C1"}, {"to_node", "J1"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 50.0}, {"total_length_m", 100.0},
             {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             // Deliberately tagged only "through" despite T-junction having left & right exits.
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"through"}}}}},
            {{"id", "E_LEFT"}, {"from_node", "J1"}, {"to_node", "C2"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 50.0}, {"total_length_m", 100.0},
             {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}},
            {{"id", "E_RIGHT"}, {"from_node", "J1"}, {"to_node", "C3"}, {"highway", "tertiary"},
             {"speed_limit_kmh", 50.0}, {"total_length_m", 100.0},
             {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}}
        }}
    };

    meso::PhysicsConfig physics;
    const auto loaded = meso::NetworkLoader::load_from_json(net_json, physics);
    EXPECT_TRUE(loaded.validation.ok());
    EXPECT_EQ(loaded.network.repaired_lane_turn_count, 2U);

    const auto eid_in = *loaded.network.find_edge("E_IN");
    const auto eid_left = *loaded.network.find_edge("E_LEFT");
    const auto eid_right = *loaded.network.find_edge("E_RIGHT");

    const auto* m_left = loaded.network.find_movement(eid_in, eid_left);
    const auto* m_right = loaded.network.find_movement(eid_in, eid_right);
    ASSERT_NE(m_left, nullptr);
    ASSERT_NE(m_right, nullptr);
    EXPECT_EQ(m_left->allowed_part_b_lanes, std::vector<meso::LaneIndex>{0});
    EXPECT_EQ(m_right->allowed_part_b_lanes, std::vector<meso::LaneIndex>{0});

    const auto targets = meso::NetworkValidator::reachable_targets(
        loaded.network, *loaded.network.find_node("C1"));
    EXPECT_EQ(targets.size(), 2U);
}

TEST(NetworkLoaderTest, LoadsAndValidatesWroclawNetwork) {
    const auto net_path = source_dir() / "data" / "processed" / "wroclaw_simulation_network.json";
    ASSERT_TRUE(std::filesystem::exists(net_path));

    meso::PhysicsConfig physics;
    const auto loaded = meso::NetworkLoader::load_from_file(net_path.string(), physics);

    EXPECT_TRUE(loaded.validation.ok());
    EXPECT_EQ(loaded.network.nodes.size(), 2906U);
    EXPECT_EQ(loaded.network.edges.size(), 9477U);

    // E9, E18, E37 dual-carriageway external entries must be merged and bidirectional.
    for (const char* map_id : {"E9", "E18", "E37"}) {
        const auto nid = loaded.network.find_node(map_id);
        ASSERT_TRUE(nid.has_value()) << "Missing external entry " << map_id;
        EXPECT_FALSE(loaded.network.nodes[*nid].incoming_edges.empty())
            << map_id << " should have incoming edges";
        EXPECT_FALSE(loaded.network.nodes[*nid].outgoing_edges.empty())
            << map_id << " should have outgoing edges";
        EXPECT_EQ(std::find(loaded.validation.zero_in_degree_endpoints.begin(),
                            loaded.validation.zero_in_degree_endpoints.end(),
                            *nid),
                  loaded.validation.zero_in_degree_endpoints.end())
            << map_id << " must not be flagged as zero_in_degree";
    }

    // Every active source in Wroclaw should reach at least one target without centroid transit.
    EXPECT_TRUE(loaded.validation.sources_without_reachable_targets.empty());
}

TEST(NetworkLoaderTest, WarnsOnMultiDegreeExternalEntry) {
    nlohmann::json net_json = {
        {"nodes", {
            {{"id", "E_MULTI"}, {"map_id", "E_M"}, {"type", "external_entry"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", nlohmann::json::array()}, {"outgoing_edge_ids", {"E1", "E2"}},
             {"topology_clockwise", {"E1", "E2"}}, {"_incident_bearings", {{"E1", 0.0}, {"E2", 90.0}}}},
            {{"id", "C1"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E1"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E1"}}, {"_incident_bearings", {{"E1", 180.0}}}},
            {{"id", "C2"}, {"type", "centroid"}, {"has_traffic_lights", false},
             {"incoming_edge_ids", {"E2"}}, {"outgoing_edge_ids", nlohmann::json::array()},
             {"topology_clockwise", {"E2"}}, {"_incident_bearings", {{"E2", 270.0}}}}
        }},
        {"edges", {
            {{"id", "E1"}, {"from_node", "E_MULTI"}, {"to_node", "C1"}, {"highway", "primary"},
             {"speed_limit_kmh", 50.0}, {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}},
            {{"id", "E2"}, {"from_node", "E_MULTI"}, {"to_node", "C2"}, {"highway", "primary"},
             {"speed_limit_kmh", 50.0}, {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
             {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}}
        }}
    };

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, meso::PhysicsConfig{});
    EXPECT_TRUE(loaded.validation.ok());
    const auto em = loaded.network.find_node("E_MULTI");
    ASSERT_TRUE(em.has_value());
    EXPECT_EQ(loaded.validation.multi_degree_external_entries, std::vector<meso::NodeId>{*em});
}

}  // namespace
