#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <string_view>

namespace meso {

using NodeId = std::uint32_t;
using EdgeId = std::uint32_t;
using VehicleId = std::uint32_t;
using LaneId = std::uint32_t;
using LaneIndex = std::uint8_t;

inline constexpr NodeId INVALID_NODE_ID = std::numeric_limits<NodeId>::max();
inline constexpr EdgeId INVALID_EDGE_ID = std::numeric_limits<EdgeId>::max();
inline constexpr VehicleId INVALID_VEHICLE_ID = std::numeric_limits<VehicleId>::max();

enum class NodeType : std::uint8_t {
    Centroid = 0,
    ExternalEntry,
    SignalizedIntersection,
    PriorityIntersection,
    MergeDiverge,
    TransitNode,
    CulDeSac,
    Unknown
};

enum class RoadClass : std::uint8_t {
    Motorway = 0,
    MotorwayLink,
    Trunk,
    TrunkLink,
    Primary,
    PrimaryLink,
    Secondary,
    SecondaryLink,
    Tertiary,
    TertiaryLink,
    Residential,
    Connector,
    Other
};

enum class TurnDirection : std::uint8_t {
    Left = 0,
    SlightLeft,
    Through,
    SlightRight,
    Right,
    Reverse,
    MergeToLeft,
    MergeToRight,
    None
};

inline NodeType parse_node_type(std::string_view s) noexcept {
    if (s == "centroid") return NodeType::Centroid;
    if (s == "external_entry") return NodeType::ExternalEntry;
    if (s == "signalized_intersection") return NodeType::SignalizedIntersection;
    if (s == "priority_intersection" || s == "intersection") return NodeType::PriorityIntersection;
    if (s == "merge_diverge") return NodeType::MergeDiverge;
    if (s == "transit_node") return NodeType::TransitNode;
    if (s == "cul_de_sac") return NodeType::CulDeSac;
    return NodeType::Unknown;
}

inline std::string_view to_string(NodeType t) noexcept {
    switch (t) {
        case NodeType::Centroid: return "centroid";
        case NodeType::ExternalEntry: return "external_entry";
        case NodeType::SignalizedIntersection: return "signalized_intersection";
        case NodeType::PriorityIntersection: return "priority_intersection";
        case NodeType::MergeDiverge: return "merge_diverge";
        case NodeType::TransitNode: return "transit_node";
        case NodeType::CulDeSac: return "cul_de_sac";
        case NodeType::Unknown: return "unknown";
    }
    return "unknown";
}

inline RoadClass parse_road_class(std::string_view s) noexcept {
    if (s == "motorway") return RoadClass::Motorway;
    if (s == "motorway_link") return RoadClass::MotorwayLink;
    if (s == "trunk") return RoadClass::Trunk;
    if (s == "trunk_link") return RoadClass::TrunkLink;
    if (s == "primary") return RoadClass::Primary;
    if (s == "primary_link") return RoadClass::PrimaryLink;
    if (s == "secondary") return RoadClass::Secondary;
    if (s == "secondary_link") return RoadClass::SecondaryLink;
    if (s == "tertiary") return RoadClass::Tertiary;
    if (s == "tertiary_link") return RoadClass::TertiaryLink;
    if (s == "residential") return RoadClass::Residential;
    if (s == "connector") return RoadClass::Connector;
    return RoadClass::Other;
}

inline std::string_view to_string(RoadClass rc) noexcept {
    switch (rc) {
        case RoadClass::Motorway: return "motorway";
        case RoadClass::MotorwayLink: return "motorway_link";
        case RoadClass::Trunk: return "trunk";
        case RoadClass::TrunkLink: return "trunk_link";
        case RoadClass::Primary: return "primary";
        case RoadClass::PrimaryLink: return "primary_link";
        case RoadClass::Secondary: return "secondary";
        case RoadClass::SecondaryLink: return "secondary_link";
        case RoadClass::Tertiary: return "tertiary";
        case RoadClass::TertiaryLink: return "tertiary_link";
        case RoadClass::Residential: return "residential";
        case RoadClass::Connector: return "connector";
        case RoadClass::Other: return "other";
    }
    return "other";
}

/// Higher integer value means higher road hierarchy priority.
inline int road_class_priority(RoadClass rc) noexcept {
    switch (rc) {
        case RoadClass::Motorway: return 10;
        case RoadClass::MotorwayLink: return 9;
        case RoadClass::Trunk: return 8;
        case RoadClass::TrunkLink: return 7;
        case RoadClass::Primary: return 6;
        case RoadClass::PrimaryLink: return 5;
        case RoadClass::Secondary: return 4;
        case RoadClass::SecondaryLink: return 3;
        case RoadClass::Tertiary: return 2;
        case RoadClass::TertiaryLink: return 1;
        case RoadClass::Residential: return 0;
        case RoadClass::Connector: return 0;
        case RoadClass::Other: return 0;
    }
    return 0;
}

inline TurnDirection parse_turn_token(std::string_view s) noexcept {
    if (s == "left" || s == "sharp_left") return TurnDirection::Left;
    if (s == "slight_left") return TurnDirection::SlightLeft;
    if (s == "through") return TurnDirection::Through;
    if (s == "slight_right") return TurnDirection::SlightRight;
    if (s == "right" || s == "sharp_right") return TurnDirection::Right;
    if (s == "reverse" || s == "u_turn") return TurnDirection::Reverse;
    if (s == "merge_to_left") return TurnDirection::MergeToLeft;
    if (s == "merge_to_right") return TurnDirection::MergeToRight;
    return TurnDirection::None;
}

inline bool is_demand_endpoint(NodeType t) noexcept {
    return t == NodeType::Centroid || t == NodeType::ExternalEntry;
}

}  // namespace meso
