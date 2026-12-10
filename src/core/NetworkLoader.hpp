#pragma once

#include "core/Config.hpp"
#include "core/NetworkValidator.hpp"
#include "core/RoadNetwork.hpp"

#include <nlohmann/json.hpp>

#include <string>
#include <utility>

namespace meso {

struct LoadedNetwork {
    RoadNetwork network;
    ValidationReport validation;
};

class NetworkLoader {
public:
    /// Loads a simulation network from a JSON file, repairs lane turns, and validates invariants.
    /// Throws std::runtime_error if file cannot be read or validation fails with errors.
    static LoadedNetwork load_from_file(const std::string& path, const PhysicsConfig& physics);

    /// Parses a simulation network from an already-loaded JSON object (useful for tests).
    static LoadedNetwork load_from_json(const nlohmann::json& root, const PhysicsConfig& physics);

    /// Classifies turn direction from radial outward bearings at the shared junction node.
    static TurnDirection classify_turn(double in_edge_radial_bearing_deg,
                                       double out_edge_radial_bearing_deg) noexcept;
};

}  // namespace meso
