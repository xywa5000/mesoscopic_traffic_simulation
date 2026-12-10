#include "core/NetworkLoader.hpp"
#include "sim/Router.hpp"

#include <gtest/gtest.h>

#include <filesystem>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

TEST(RouterTest, ForbidsCentroidTransitAndMatchesDijkstraWithAStar) {
    // Graph: C1 -> J1 -> J2 -> C3, plus shortcut C1 -> C2 -> C3 through Centroid C2.
    // The shortcut via C2 must NOT be used because C2 is a Centroid.
    auto make_node = [](const char* id, const char* type, double lon, double lat,
                        std::vector<std::string> in_e, std::vector<std::string> out_e) {
        nlohmann::json bearings = nlohmann::json::object();
        nlohmann::json topo = nlohmann::json::array();
        for (const auto& e : in_e) { bearings[e] = 0.0; topo.push_back(e); }
        for (const auto& e : out_e) { bearings[e] = 180.0; topo.push_back(e); }
        return nlohmann::json{
            {"id", id}, {"type", type}, {"has_traffic_lights", false},
            {"coords", {lon, lat}},
            {"incoming_edge_ids", in_e}, {"outgoing_edge_ids", out_e},
            {"topology_clockwise", topo}, {"_incident_bearings", bearings}
        };
    };

    auto make_edge = [](const char* id, const char* from, const char* to, double len_m) {
        return nlohmann::json{
            {"id", id}, {"from_node", from}, {"to_node", to}, {"highway", "primary"},
            {"speed_limit_kmh", 36.0},  // 10 m/s
            {"total_length_m", len_m},
            {"part_a", {{"length_m", len_m - 10.0}, {"lanes_count", 1}}},
            {"part_b", {{"length_m", 10.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}
        };
    };

    nlohmann::json net_json = {
        {"nodes", {
            make_node("C1", "centroid", 17.00, 51.10, {}, {"E_C1_J1", "E_C1_C2"}),
            make_node("C2", "centroid", 17.01, 51.10, {"E_C1_C2"}, {"E_C2_C3"}),
            make_node("J1", "priority_intersection", 17.00, 51.11, {"E_C1_J1"}, {"E_J1_J2"}),
            make_node("J2", "priority_intersection", 17.02, 51.11, {"E_J1_J2"}, {"E_J2_C3"}),
            make_node("C3", "centroid", 17.02, 51.10, {"E_J2_C3", "E_C2_C3"}, {})
        }},
        {"edges", {
            make_edge("E_C1_C2", "C1", "C2", 50.0),
            make_edge("E_C2_C3", "C2", "C3", 50.0),
            make_edge("E_C1_J1", "C1", "J1", 200.0),
            make_edge("E_J1_J2", "J1", "J2", 200.0),
            make_edge("E_J2_C3", "J2", "C3", 200.0)
        }}
    };

    const auto loaded = meso::NetworkLoader::load_from_json(net_json, meso::PhysicsConfig{});
    ASSERT_TRUE(loaded.validation.ok());

    const auto c1 = *loaded.network.find_node("C1");
    const auto c2 = *loaded.network.find_node("C2");
    const auto c3 = *loaded.network.find_node("C3");

    auto dijkstra = meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra);
    auto astar = meso::create_router(loaded.network, meso::RoutingAlgorithm::AStar);

    const auto r_d = dijkstra->compute_route(c1, c3);
    const auto r_a = astar->compute_route(c1, c3);

    ASSERT_TRUE(r_d.found);
    ASSERT_TRUE(r_a.found);
    EXPECT_DOUBLE_EQ(r_d.t_theoretical, 60.0);
    EXPECT_DOUBLE_EQ(r_a.t_theoretical, 60.0);
    EXPECT_EQ(r_d.path, r_a.path);
    EXPECT_EQ(r_d.path.size(), 3U);

    // Ensure C2 does not appear as an intermediate node on the path.
    for (std::size_t i = 0; i + 1 < r_d.path.size(); ++i) {
        EXPECT_NE(loaded.network.edges[r_d.path[i]].to_node, c2);
    }

    // C1 -> C2 directly IS allowed as target.
    const auto r_c2 = dijkstra->compute_route(c1, c2);
    ASSERT_TRUE(r_c2.found);
    EXPECT_DOUBLE_EQ(r_c2.t_theoretical, 5.0);
}

TEST(RouterTest, WroclawDijkstraMatchesAStarOnSamplePairs) {
    const auto net_path = source_dir() / "data" / "processed" / "wroclaw_simulation_network.json";
    const auto loaded = meso::NetworkLoader::load_from_file(net_path.string(), meso::PhysicsConfig{});

    auto dijkstra = meso::create_router(loaded.network, meso::RoutingAlgorithm::Dijkstra);
    auto astar = meso::create_router(loaded.network, meso::RoutingAlgorithm::AStar);

    const auto e1 = *loaded.network.find_node("E1");
    const auto c1 = *loaded.network.find_node("C1");
    const auto e5 = *loaded.network.find_node("E5");

    for (auto [src, dst] : {std::pair{e1, c1}, std::pair{c1, e5}, std::pair{e1, e5}}) {
        const auto rd = dijkstra->compute_route(src, dst);
        const auto ra = astar->compute_route(src, dst);
        ASSERT_TRUE(rd.found);
        ASSERT_TRUE(ra.found);
        EXPECT_NEAR(rd.t_theoretical, ra.t_theoretical, 1e-9);
        for (std::size_t i = 0; i + 1 < rd.path.size(); ++i) {
            const meso::NodeId mid = loaded.network.edges[rd.path[i]].to_node;
            EXPECT_NE(loaded.network.nodes[mid].type, meso::NodeType::Centroid);
        }
    }
}

}  // namespace
