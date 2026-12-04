"""
tests/unit/test_simulation_graph.py

Unit tests for build_simulation_graph module:
1. Spatial clustering of intersections on the same elevation layer.
2. Isolation of grade-separated structures (layer != 0 / bridges).
3. Directed edge generation with Part A and Part B approach partitioning.
4. Azimuthal clockwise topology sorting.
5. Signalized intersection flag detection.
"""

import pytest
from scripts.data_prep.build_simulation_graph import (
    cluster_intersection_nodes,
    build_simulation_graph,
    compute_bearing,
    haversine_distance,
)


def test_haversine_distance():
    # Distance between Wrocław Rynek and a point ~111m north should be ~111m
    lon = 17.0320
    lat1 = 51.1098
    lat2 = 51.1108  # ~0.001 deg lat ~ 111 m
    dist = haversine_distance(lon, lat1, lon, lat2)
    assert 105.0 <= dist <= 115.0


def test_compute_bearing():
    # Due North: 0 deg
    assert compute_bearing(17.0, 51.0, 17.0, 51.1) == pytest.approx(0.0, abs=1.0)
    # Due East: 90 deg
    assert compute_bearing(17.0, 51.0, 17.1, 51.0) == pytest.approx(90.0, abs=1.0)
    # Due South: 180 deg
    assert compute_bearing(17.0, 51.1, 17.0, 51.0) == pytest.approx(180.0, abs=1.0)
    # Due West: 270 deg
    assert compute_bearing(17.1, 51.0, 17.0, 51.0) == pytest.approx(270.0, abs=1.0)


def test_cluster_same_layer_merges():
    # Two nodes 10m apart on layer 0 should merge
    nodes_coords = {
        101: (17.00000, 51.00000),
        102: (17.00010, 51.00000),  # ~7m east
    }
    node_layers = {101: 0, 102: 0}
    clusters = cluster_intersection_nodes(
        candidate_node_ids={101, 102},
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids={102},
        cluster_radius_m=20.0,
    )
    assert len(clusters) == 1
    assert set(clusters[0]["member_node_ids"]) == {101, 102}
    assert clusters[0]["has_traffic_lights"] is True
    assert clusters[0]["layer"] == 0


def test_cluster_different_layers_stay_separate():
    # Two nodes at the exact same coordinates, but one on layer 0 and one on bridge (layer 1)
    nodes_coords = {
        201: (17.00000, 51.00000),
        202: (17.00000, 51.00000),  # 0m apart!
    }
    node_layers = {201: 0, 202: 1}  # Different layers!
    clusters = cluster_intersection_nodes(
        candidate_node_ids={201, 202},
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids=set(),
        cluster_radius_m=20.0,
    )
    # Must NOT be merged!
    assert len(clusters) == 2
    layers = {c["layer"] for c in clusters}
    assert layers == {0, 1}


def test_build_simulation_graph_toy_network():
    # Mini network: 2 intersections connected by 200m road
    toy_data = {
        "skeleton_nodes": {
            "1": [17.0000, 51.0000],
            "2": [17.0010, 51.0000],
            "3": [17.0028, 51.0000],  # ~195m away
        },
        "skeleton_ways": [
            {
                "id": 999,
                "name": "Ulica Testowa",
                "highway": "primary",
                "rank": 3,
                "is_bridge": False,
                "oneway": "yes",
                "lanes": 2,
                "turn_lanes": "left|through",
                "maxspeed": "50",
                "layer": 0,
                "node_ids": [1, 2, 3],
                "coords": [[17.0000, 51.0000], [17.0010, 51.0000], [17.0028, 51.0000]],
            }
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [3],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=20.0, pocket_default_length_m=50.0)

    assert graph["metadata"]["total_nodes"] == 2
    assert graph["metadata"]["total_edges"] == 1

    edge = graph["edges"][0]
    assert edge["name"] == "Ulica Testowa"
    assert edge["speed_limit_kmh"] == 50
    assert edge["part_a"]["lanes_count"] == 2
    # Part B should be 50m with 2 lanes
    assert edge["part_b"]["length_m"] == 50.0
    assert edge["part_b"]["lanes_count"] == 2
    assert edge["part_b"]["lane_turns"] == ["left", "through"]
    assert edge["total_length_m"] == pytest.approx(195.0, abs=10.0)
    assert edge["part_a"]["length_m"] == pytest.approx(edge["total_length_m"] - 50.0, abs=1.0)

    # The destination intersection should have traffic signals
    dest_node = next(n for n in graph["nodes"] if n["id"] == edge["to_node"])
    assert dest_node["has_traffic_lights"] is True


def test_transit_node_contraction_sums_lengths():
    # Chain of 3 ways: Node 1 -> Node 2 -> Node 3 -> Node 4
    # Node 2 and Node 3 are degree-2 transit nodes (consecutive segments)
    # The contraction should merge all into a single edge Node 1 -> Node 4, summing lengths!
    toy_chain = {
        "skeleton_nodes": {
            "1": [17.0000, 51.0000],
            "2": [17.0010, 51.0000],
            "3": [17.0020, 51.0000],
            "4": [17.0030, 51.0000],
        },
        "skeleton_ways": [
            {
                "id": 101,
                "name": "Autostrada",
                "highway": "motorway",
                "rank": 1,
                "is_bridge": False,
                "oneway": "yes",
                "lanes": 2,
                "turn_lanes": None,
                "maxspeed": "140",
                "layer": 0,
                "node_ids": [1, 2],
                "coords": [[17.0000, 51.0000], [17.0010, 51.0000]],  # ~70m
            },
            {
                "id": 102,
                "name": "Autostrada",
                "highway": "motorway",
                "rank": 1,
                "is_bridge": False,
                "oneway": "yes",
                "lanes": 2,
                "turn_lanes": None,
                "maxspeed": "140",
                "layer": 0,
                "node_ids": [2, 3],
                "coords": [[17.0010, 51.0000], [17.0020, 51.0000]],  # ~70m
            },
            {
                "id": 103,
                "name": "Autostrada",
                "highway": "motorway",
                "rank": 1,
                "is_bridge": False,
                "oneway": "yes",
                "lanes": 2,
                "turn_lanes": None,
                "maxspeed": "140",
                "layer": 0,
                "node_ids": [3, 4],
                "coords": [[17.0020, 51.0000], [17.0030, 51.0000]],  # ~70m
            },
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [],
    }

    graph = build_simulation_graph(toy_chain, cluster_radius_m=20.0, pocket_default_length_m=50.0)

    # Intermediate nodes 2 and 3 must be contracted away!
    assert graph["metadata"]["total_nodes"] == 2
    assert graph["metadata"]["total_edges"] == 1

    edge = graph["edges"][0]
    # Sum of 3 x ~70m = ~210m
    assert edge["total_length_m"] == pytest.approx(210.0, abs=10.0)
    assert edge["part_b"]["length_m"] == 50.0
    assert edge["part_a"]["length_m"] == pytest.approx(edge["total_length_m"] - 50.0, abs=1.0)
    assert edge["speed_limit_kmh"] == 140

    # Verify _incident_bearings stays synchronized with merged EDGE_M_* edges
    for node in graph["nodes"]:
        incident = set(node["incoming_edge_ids"] + node["outgoing_edge_ids"])
        assert set(node["_incident_bearings"].keys()) == incident
        assert set(node["topology_clockwise"]) == incident


def test_two_way_turn_lanes_backward_separation():
    from scripts.utils.road_hierarchy import get_osmium_filter_expressions

    exprs = get_osmium_filter_expressions("tertiary")
    assert "n/highway=traffic_signals" in exprs

    toy_twoway = {
        "skeleton_nodes": {
            "1": [17.0000, 51.0000],
            "2": [17.0020, 51.0000],
        },
        "skeleton_ways": [
            {
                "id": 500,
                "name": "Dwukierunkowa",
                "highway": "primary",
                "rank": 3,
                "is_bridge": False,
                "oneway": "no",
                "lanes": 2,
                "turn_lanes": "left|through",
                "turn_lanes_backward": "through|right",
                "maxspeed": "50",
                "layer": 0,
                "node_ids": [1, 2],
                "coords": [[17.0000, 51.0000], [17.0020, 51.0000]],
            }
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [],
    }

    graph = build_simulation_graph(toy_twoway, cluster_radius_m=20.0, pocket_default_length_m=50.0)
    assert len(graph["edges"]) == 2
    fwd = next(e for e in graph["edges"] if e["coords"][0][0] < e["coords"][-1][0])
    bwd = next(e for e in graph["edges"] if e["coords"][0][0] > e["coords"][-1][0])
    assert fwd["part_b"]["lane_turns"] == ["left", "through"]
    assert bwd["part_b"]["lane_turns"] == ["through", "right"]


def test_snap_traffic_signals_along_approach():
    from scripts.data_prep.build_simulation_graph import snap_traffic_signals_to_junctions

    # One-way road: node 1 -> node 2 (signal at 30m before node 3) -> node 3
    # Plus mid-block signal 120m from endpoints that must NOT snap
    nodes_coords = {
        1: (17.00000, 51.00000),
        2: (17.00200, 51.00000),  # ~140m east of 1
        3: (17.00240, 51.00000),  # ~28m east of 2
        10: (17.01000, 51.00000),
        11: (17.01200, 51.00000),  # ~140m east of 10
        12: (17.01400, 51.00000),  # ~140m east of 11
    }
    skeleton_ways = [
        {
            "highway": "primary",
            "oneway": "yes",
            "node_ids": [1, 2, 3],
        },
        {
            "highway": "primary",
            "oneway": "no",
            "node_ids": [10, 11, 12],
        },
    ]
    candidate_nids = {1, 3, 10, 12}
    snapped = snap_traffic_signals_to_junctions(
        skeleton_ways=skeleton_ways,
        candidate_nids=candidate_nids,
        nodes_coords=nodes_coords,
        traffic_signal_nids={2, 11},
        signal_snap_radius_m=45.0,
    )
    assert 3 in snapped   # Downstream junction within 45m
    assert 1 not in snapped
    assert 10 not in snapped and 12 not in snapped  # >45m mid-block crosswalk does not snap


def test_dual_carriageway_box_merges_into_single_intersection():
    # 4 corners of a dual-carriageway intersection (~22m apart, diagonal ~31m)
    # plus a separate intersection ~70m east that must stay distinct
    nodes_coords = {
        1: (17.00000, 51.00000),
        2: (17.00031, 51.00000),  # ~22m east
        3: (17.00000, 51.00020),  # ~22m north
        4: (17.00031, 51.00020),  # ~31m diagonal
        5: (17.00130, 51.00000),  # ~70m east of node 2 (separate junction)
    }
    node_layers = {k: 0 for k in nodes_coords}
    clusters = cluster_intersection_nodes(
        candidate_node_ids=set(nodes_coords.keys()),
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids={1},
        cluster_radius_m=35.0,
    )
    assert len(clusters) == 2
    sizes = sorted(len(c["member_node_ids"]) for c in clusters)
    assert sizes == [1, 4]
    big = next(c for c in clusters if len(c["member_node_ids"]) == 4)
    assert big["has_traffic_lights"] is True
