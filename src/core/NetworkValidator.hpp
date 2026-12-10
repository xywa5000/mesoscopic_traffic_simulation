#pragma once

#include "core/RoadNetwork.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace meso {

struct ValidationReport {
    std::vector<std::string> errors;
    std::vector<std::string> warnings;

    std::vector<NodeId> zero_in_degree_endpoints;
    std::vector<NodeId> zero_out_degree_endpoints;
    std::vector<NodeId> multi_degree_external_entries;
    std::vector<NodeId> sources_without_reachable_targets;

    std::size_t repaired_lane_turns = 0;

    bool ok() const noexcept { return errors.empty(); }
};

class NetworkValidator {
public:
    static ValidationReport validate(const RoadNetwork& network);

    /// Returns all valid target NodeIds (Centroid or ExternalEntry with in_degree > 0)
    /// reachable from `source` without passing through any intermediate Centroid node.
    static std::vector<NodeId> reachable_targets(const RoadNetwork& network, NodeId source);
};

}  // namespace meso
