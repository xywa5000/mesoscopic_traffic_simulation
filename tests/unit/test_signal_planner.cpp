#include "core/NetworkLoader.hpp"
#include "core/SignalPlanner.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <unordered_set>

namespace {

std::filesystem::path source_dir() {
    return std::filesystem::path(MESO_SOURCE_DIR);
}

nlohmann::json make_4way_signalized_json(bool primary_ns_tertiary_ew) {
    const std::string ns_hw = primary_ns_tertiary_ew ? "primary" : "tertiary";
    const std::string ew_hw = "tertiary";

    auto make_arm_node = [](const char* id, const char* in_e, const char* out_e, double bearing) {
        return nlohmann::json{
            {"id", id}, {"type", "centroid"}, {"has_traffic_lights", false},
            {"incoming_edge_ids", {in_e}}, {"outgoing_edge_ids", {out_e}},
            {"topology_clockwise", {out_e, in_e}},
            {"_incident_bearings", {{in_e, bearing}, {out_e, bearing}}}
        };
    };

    auto make_edge = [](const char* id, const char* from, const char* to, const std::string& hw) {
        return nlohmann::json{
            {"id", id}, {"from_node", from}, {"to_node", to}, {"highway", hw},
            {"speed_limit_kmh", 50.0}, {"total_length_m", 100.0},
            {"part_a", {{"length_m", 50.0}, {"lanes_count", 1}}},
            {"part_b", {{"length_m", 50.0}, {"lanes_count", 1}, {"lane_turns", {"none"}}}}
        };
    };

    return nlohmann::json{
        {"nodes", {
            make_arm_node("N", "J_N", "N_J", 180.0),
            make_arm_node("E", "J_E", "E_J", 270.0),
            make_arm_node("S", "J_S", "S_J", 0.0),
            make_arm_node("W", "J_W", "W_J", 90.0),
            {
                {"id", "J"}, {"type", "signalized_intersection"}, {"has_traffic_lights", true},
                {"incoming_edge_ids", {"N_J", "E_J", "S_J", "W_J"}},
                {"outgoing_edge_ids", {"J_N", "J_E", "J_S", "J_W"}},
                {"topology_clockwise", {"J_N", "N_J", "J_E", "E_J", "J_S", "S_J", "J_W", "W_J"}},
                {"_incident_bearings", {
                    {"N_J", 0.0}, {"J_N", 0.0},
                    {"E_J", 90.0}, {"J_E", 90.0},
                    {"S_J", 180.0}, {"J_S", 180.0},
                    {"W_J", 270.0}, {"J_W", 270.0}
                }}
            }
        }},
        {"edges", {
            make_edge("N_J", "N", "J", ns_hw), make_edge("J_N", "J", "N", ns_hw),
            make_edge("S_J", "S", "J", ns_hw), make_edge("J_S", "J", "S", ns_hw),
            make_edge("E_J", "E", "J", ew_hw), make_edge("J_E", "J", "E", ew_hw),
            make_edge("W_J", "W", "J", ew_hw), make_edge("J_W", "J", "W", ew_hw)
        }}
    };
}

TEST(SignalPlannerTest, FourWayIntersectionConflictMatrixAndMinimumPhases) {
    const auto loaded = meso::NetworkLoader::load_from_json(
        make_4way_signalized_json(true), meso::PhysicsConfig{});
    ASSERT_TRUE(loaded.validation.ok());

    meso::SignalConfig sig_cfg;
    sig_cfg.cycle_sec = 90.0;
    sig_cfg.all_red_sec = 3.0;
    sig_cfg.min_green_sec = 10.0;

    const auto plans = meso::SignalPlanner::plan_all(loaded.network, sig_cfg);
    EXPECT_TRUE(plans.warnings.empty());

    const auto j_id = *loaded.network.find_node("J");
    const auto* plan = plans.get_plan(j_id);
    ASSERT_NE(plan, nullptr);

    // 4-way with left/through/right has chromatic number 4:
    // (NS through+right), (NS left), (EW through+right), (EW left).
    EXPECT_EQ(plan->phases.size(), 4U);
    EXPECT_DOUBLE_EQ(plan->cycle_sec, 90.0);
    EXPECT_FALSE(plan->cycle_extended);

    // Every movement within the same phase must be conflict-free, and all 12 movements covered.
    std::size_t total_movs = 0;
    const meso::Node& j_node = loaded.network.nodes[j_id];
    for (const auto& ph : plan->phases) {
        total_movs += ph.movements.size();
        for (std::size_t a = 0; a < ph.movements.size(); ++a) {
            for (std::size_t b = a + 1; b < ph.movements.size(); ++b) {
                EXPECT_FALSE(meso::SignalPlanner::movements_conflict(
                    loaded.network, j_node,
                    ph.movements[a].first, ph.movements[a].second,
                    ph.movements[b].first, ph.movements[b].second));
            }
        }
    }
    EXPECT_EQ(total_movs, 12U);

    // Primary phases must receive strictly longer green than tertiary phases.
    double max_primary_green = 0.0;
    double max_tertiary_green = 0.0;
    for (const auto& ph : plan->phases) {
        const double g = ph.green_end_sec - ph.green_start_sec;
        EXPECT_GE(g, sig_cfg.min_green_sec - 1e-9);
        if (ph.priority_weight > 5.0) {
            max_primary_green = std::max(max_primary_green, g);
        } else {
            max_tertiary_green = std::max(max_tertiary_green, g);
        }
    }
    EXPECT_GT(max_primary_green, max_tertiary_green);

    // Verify all-red clearance interval returns -1 and is_green == false.
    const double first_red_t = plan->phases[0].green_end_sec + 0.5;
    EXPECT_EQ(plan->active_phase_at(first_red_t), -1);
}

TEST(SignalPlannerTest, ExtendsCycleWhenCycleTooShortAndPlansAllWroclawSignals) {
    const auto loaded = meso::NetworkLoader::load_from_json(
        make_4way_signalized_json(false), meso::PhysicsConfig{});
    meso::SignalConfig tight_cfg;
    tight_cfg.cycle_sec = 30.0;  // 4 * (10 + 3) = 52s needed
    tight_cfg.all_red_sec = 3.0;
    tight_cfg.min_green_sec = 10.0;

    const auto tight_plans = meso::SignalPlanner::plan_all(loaded.network, tight_cfg);
    EXPECT_FALSE(tight_plans.warnings.empty());
    const auto* j_plan = tight_plans.get_plan(*loaded.network.find_node("J"));
    ASSERT_NE(j_plan, nullptr);
    EXPECT_TRUE(j_plan->cycle_extended);
    EXPECT_DOUBLE_EQ(j_plan->cycle_sec, 52.0);

    // Also plan all 317 signalized intersections on Wroclaw network.
    const auto wro_path = source_dir() / "data" / "processed" / "wroclaw_simulation_network.json";
    const auto wro_loaded = meso::NetworkLoader::load_from_file(wro_path.string(), meso::PhysicsConfig{});
    const auto wro_plans = meso::SignalPlanner::plan_all(wro_loaded.network, meso::SignalConfig{});
    EXPECT_EQ(wro_plans.plans.size(), 317U);

    // Check every signalized node's plan covers all legal movements without intra-phase conflicts.
    for (const auto& plan : wro_plans.plans) {
        const auto& node = wro_loaded.network.nodes[plan.node_id];
        for (const auto& ph : plan.phases) {
            for (std::size_t a = 0; a < ph.movements.size(); ++a) {
                for (std::size_t b = a + 1; b < ph.movements.size(); ++b) {
                    ASSERT_FALSE(meso::SignalPlanner::movements_conflict(
                        wro_loaded.network, node,
                        ph.movements[a].first, ph.movements[a].second,
                        ph.movements[b].first, ph.movements[b].second));
                }
            }
        }
    }
}

}  // namespace
