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


def test_signal_snaps_across_way_split_to_centroid_gateway():
    from scripts.data_prep.build_simulation_graph import snap_traffic_signals_to_junctions

    # Skeleton road split at node 3 (degree-2 way endpoint) between signal node 2 and gateway node 4.
    # Node 4 is degree 2 in skeleton_adj (1 -> 4 -> 5), connected only to centroid C1 via connector.
    nodes_coords = {
        1: (17.00000, 51.00000),
        2: (17.00140, 51.00000),   # ~98m east of 1 (signal)
        3: (17.00155, 51.00000),   # ~10.5m east of 2 (OSM way split, deg 2)
        4: (17.00175, 51.00000),   # ~14m east of 3 (~24.5m from signal 2, gateway to C1)
        5: (17.00320, 51.00000),   # ~100m east of 4
    }
    skeleton_ways = [
        {
            "id": 1001,
            "name": "Główna",
            "highway": "tertiary",
            "rank": 5,
            "is_bridge": False,
            "oneway": "no",
            "lanes": 1,
            "maxspeed": "50",
            "layer": 0,
            "node_ids": [1, 2, 3],
            "coords": [[17.00000, 51.00000], [17.00140, 51.00000], [17.00155, 51.00000]],
        },
        {
            "id": 1002,
            "name": "Główna",
            "highway": "tertiary",
            "rank": 5,
            "is_bridge": False,
            "oneway": "no",
            "lanes": 1,
            "maxspeed": "50",
            "layer": 0,
            "node_ids": [3, 4, 5],
            "coords": [[17.00155, 51.00000], [17.00175, 51.00000], [17.00320, 51.00000]],
        },
    ]

    # Signal snapping across the way-split still resolves to gateway node 4,
    # while classify_node_types strips signals on straight 2-road-arm roads (pedestrian crossings).
    snapped = snap_traffic_signals_to_junctions(
        skeleton_ways=skeleton_ways,
        candidate_nids={1, 4, 5},
        nodes_coords=nodes_coords,
        traffic_signal_nids={2},
        signal_snap_radius_m=45.0,
    )
    assert 4 in snapped

    toy_data = {
        "skeleton_nodes": {str(k): list(v) for k, v in nodes_coords.items()},
        "skeleton_ways": skeleton_ways,
        "centroids": [
            {"id": "centroid_1", "short_id": "C1", "lon": 17.00175, "lat": 51.00100}
        ],
        "external_entries": [],
        "connectors": [
            {"from": "centroid_1", "to": 4, "length_m": 111.0}
        ],
        "traffic_signals": [2],
    }

    graph = build_simulation_graph(
        toy_data,
        cluster_radius_m=35.0,
        pocket_default_length_m=50.0,
        signal_snap_radius_m=45.0,
    )

    sig_nodes = [n for n in graph["nodes"] if n["type"] == "signalized_intersection"]
    assert len(sig_nodes) == 0
    prio_nodes = [n for n in graph["nodes"] if n["type"] == "priority_intersection"]
    assert len(prio_nodes) == 1
    assert prio_nodes[0]["has_traffic_lights"] is False


def test_wide_dual_carriageway_cycle_merges_via_graph():
    # 4 corners of a ~50m x ~50m dual-carriageway intersection (diagonal ~71m > 63m spatial cap)
    # plus a separate junction ~120m east.
    toy_data = {
        "skeleton_nodes": {
            "1": [17.00000, 51.00000],
            "2": [17.00072, 51.00000],   # ~50m east
            "3": [17.00000, 51.00045],   # ~50m north
            "4": [17.00072, 51.00045],   # ~71m diagonal from 1
            "10": [17.00000, 50.99900],
            "11": [17.00072, 51.00150],
            "12": [17.00240, 51.00000],  # ~118m east of 2 (separate junction)
            "13": [17.00240, 50.99900],
        },
        "skeleton_ways": [
            {
                "id": 1, "name": "Aleja", "highway": "secondary", "rank": 4,
                "oneway": "yes", "layer": 0, "node_ids": [1, 2, 12],
                "coords": [[17.00000, 51.00000], [17.00072, 51.00000], [17.00240, 51.00000]],
            },
            {
                "id": 2, "name": "Aleja", "highway": "secondary", "rank": 4,
                "oneway": "yes", "layer": 0, "node_ids": [4, 3],
                "coords": [[17.00072, 51.00045], [17.00000, 51.00045]],
            },
            {
                "id": 3, "name": "Poprzeczna", "highway": "tertiary", "rank": 5,
                "oneway": "yes", "layer": 0, "node_ids": [10, 1, 3],
                "coords": [[17.00000, 50.99900], [17.00000, 51.00000], [17.00000, 51.00045]],
            },
            {
                "id": 4, "name": "Poprzeczna", "highway": "tertiary", "rank": 5,
                "oneway": "yes", "layer": 0, "node_ids": [11, 4, 2],
                "coords": [[17.00072, 51.00150], [17.00072, 51.00045], [17.00072, 51.00000]],
            },
            {
                "id": 5, "name": "Boczna", "highway": "tertiary", "rank": 5,
                "oneway": "no", "layer": 0, "node_ids": [12, 13],
                "coords": [[17.00240, 51.00000], [17.00240, 50.99900]],
            },
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [1],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=35.0, pocket_default_length_m=50.0)
    sig_nodes = [n for n in graph["nodes"] if n["type"] == "signalized_intersection"]
    assert len(sig_nodes) == 1
    assert sig_nodes[0]["has_traffic_lights"] is True


def test_approach_gateway_with_signal_merges_into_arterial_junction():
    # Models Śniadeckich/Kochanowskiego pattern:
    # A centroid gateway (node 2, straight-road deg=2) sits ~40m upstream of a real
    # arterial junction (node 3, deg=4) and carries the stop-line traffic signal.
    toy_data = {
        "skeleton_nodes": {
            "1": [17.00000, 51.00150],
            "2": [17.00000, 51.00036],   # ~40m north of 3 (gateway + stop-line signal)
            "3": [17.00000, 51.00000],   # real 4-way arterial junction
            "4": [17.00000, 50.99850],
            "5": [16.99850, 51.00000],
            "6": [17.00150, 51.00000],
        },
        "skeleton_ways": [
            {
                "id": 1, "name": "Aleja", "highway": "secondary", "rank": 4,
                "oneway": "yes", "layer": 0, "node_ids": [1, 2, 3, 4],
                "coords": [
                    [17.00000, 51.00150], [17.00000, 51.00036],
                    [17.00000, 51.00000], [17.00000, 50.99850],
                ],
            },
            {
                "id": 2, "name": "Poprzeczna", "highway": "tertiary", "rank": 5,
                "oneway": "no", "layer": 0, "node_ids": [5, 3, 6],
                "coords": [[16.99850, 51.00000], [17.00000, 51.00000], [17.00150, 51.00000]],
            },
        ],
        "centroids": [
            {"id": "centroid_1", "short_id": "C1", "lon": 16.99900, "lat": 51.00080}
        ],
        "external_entries": [],
        "connectors": [
            {"from": "centroid_1", "to": 2, "length_m": 100.0}
        ],
        "traffic_signals": [2],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=35.0, pocket_default_length_m=50.0)
    sig_nodes = [n for n in graph["nodes"] if n["type"] == "signalized_intersection"]
    assert len(sig_nodes) == 1
    assert sig_nodes[0]["has_traffic_lights"] is True
    # Gateway node 2 must be merged into arterial junction 3 (5 INT_* + 1 CENTROID = 6 nodes)
    int_nodes = [n for n in graph["nodes"] if n["id"].startswith("INT_")]
    assert len(int_nodes) == 5


def test_flared_y_fork_dual_carriageway_merges_into_single_intersection():
    # Models Kołłątaja/Kościuszki pattern:
    # Two-way side street splits at node 3 into two ~43m one-way flare legs meeting
    # opposite one-way carriageways of "Aleja" (~38m apart, > 35m spatial radius).
    toy_data = {
        "skeleton_nodes": {
            "10": [17.00000, 50.99850],
            "1": [17.00000, 51.00000],   # NB carriageway x side street
            "11": [17.00000, 51.00150],
            "20": [17.00054, 51.00150],
            "2": [17.00054, 51.00000],   # ~38m east of 1 (SB carriageway x side street)
            "21": [17.00054, 50.99850],
            "3": [17.00027, 50.99965],   # ~43m south of both 1 and 2 (flare split)
            "30": [17.00027, 50.99850],
        },
        "skeleton_ways": [
            {
                "id": 1, "name": "Aleja", "highway": "tertiary", "rank": 5,
                "oneway": "yes", "layer": 0, "node_ids": [10, 1, 11],
                "coords": [[17.00000, 50.99850], [17.00000, 51.00000], [17.00000, 51.00150]],
            },
            {
                "id": 2, "name": "Aleja", "highway": "tertiary", "rank": 5,
                "oneway": "yes", "layer": 0, "node_ids": [20, 2, 21],
                "coords": [[17.00054, 51.00150], [17.00054, 51.00000], [17.00054, 50.99850]],
            },
            {
                "id": 3, "name": "Boczna", "highway": "tertiary", "rank": 5,
                "oneway": "no", "layer": 0, "node_ids": [30, 3],
                "coords": [[17.00027, 50.99850], [17.00027, 50.99965]],
            },
            {
                "id": 4, "name": "Boczna", "highway": "tertiary", "rank": 5,
                "oneway": "yes", "layer": 0, "node_ids": [3, 1],
                "coords": [[17.00027, 50.99965], [17.00000, 51.00000]],
            },
            {
                "id": 5, "name": "Boczna", "highway": "tertiary", "rank": 5,
                "oneway": "yes", "layer": 0, "node_ids": [2, 3],
                "coords": [[17.00054, 51.00000], [17.00027, 50.99965]],
            },
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [1, 2],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=35.0, pocket_default_length_m=50.0)
    sig_nodes = [n for n in graph["nodes"] if n["type"] == "signalized_intersection"]
    assert len(sig_nodes) == 1


def test_large_roundabout_merges_and_detects_approach_signal():
    # Large roundabout (~125m diameter > old 95m cap) with 4 segments (~95m each)
    # and a traffic signal on the west approach 25m before entering the roundabout.
    toy_data = {
        "skeleton_nodes": {
            "1": [17.00000, 51.00056],   # North (~62m from center)
            "2": [17.00090, 51.00000],   # East (~63m from center)
            "3": [17.00000, 50.99944],   # South (~62m from center)
            "4": [16.99910, 51.00000],   # West (~63m from center)
            "10": [17.00000, 51.00180],
            "20": [17.00250, 51.00000],
            "30": [17.00000, 50.99820],
            "40": [16.99750, 51.00000],
            "41": [16.99875, 51.00000],  # Signal ~25m west of entry node 4
        },
        "skeleton_ways": [
            {
                "id": 1, "name": "Rondo", "highway": "primary", "rank": 3,
                "oneway": "yes", "junction": "roundabout", "layer": 0,
                "node_ids": [1, 2, 3, 4, 1],
                "coords": [
                    [17.00000, 51.00056], [17.00090, 51.00000],
                    [17.00000, 50.99944], [16.99910, 51.00000], [17.00000, 51.00056],
                ],
            },
            {
                "id": 2, "name": "Wlot N", "highway": "primary", "rank": 3,
                "oneway": "no", "layer": 0, "node_ids": [10, 1],
                "coords": [[17.00000, 51.00180], [17.00000, 51.00056]],
            },
            {
                "id": 3, "name": "Wlot E", "highway": "primary", "rank": 3,
                "oneway": "no", "layer": 0, "node_ids": [2, 20],
                "coords": [[17.00090, 51.00000], [17.00250, 51.00000]],
            },
            {
                "id": 4, "name": "Wlot S", "highway": "primary", "rank": 3,
                "oneway": "no", "layer": 0, "node_ids": [3, 30],
                "coords": [[17.00000, 50.99944], [17.00000, 50.99820]],
            },
            {
                "id": 5, "name": "Wlot W", "highway": "primary", "rank": 3,
                "oneway": "yes", "layer": 0, "node_ids": [40, 41, 4],
                "coords": [[16.99750, 51.00000], [16.99875, 51.00000], [16.99910, 51.00000]],
            },
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [41],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=35.0, pocket_default_length_m=50.0)
    sig_nodes = [n for n in graph["nodes"] if n["type"] == "signalized_intersection"]
    assert len(sig_nodes) == 1
    assert sig_nodes[0]["has_traffic_lights"] is True


def test_extract_face_gateways_preserves_distinct_streets_and_oneway():
    from scripts.data_prep.contract_network import extract_face_gateways

    nodes = {
        1: (17.00000, 51.00000),  # skeleton node: Ulica A (one-way entry into block)
        2: (17.00043, 51.00000),  # ~30m east: Ulica B (two-way, different street -> must stay separate!)
        3: (17.00200, 51.00000),  # ~140m east: Ulica C leg 1
        4: (17.00220, 51.00000),  # ~14m east of 3: Ulica C leg 2 (same street name -> merges!)
        10: (17.00000, 51.00050),
        11: (17.00043, 51.00050),
        12: (17.00210, 51.00050),
    }
    minor_ways = [
        {"name": "Ulica A", "oneway": "yes", "node_ids": [1, 10]},   # only enters block
        {"name": "Ulica B", "oneway": "no", "node_ids": [2, 11]},    # bidirectional
        {"name": "Ulica C", "oneway": "yes", "node_ids": [3, 12]},   # entry leg
        {"name": "Ulica C", "oneway": "yes", "node_ids": [12, 4]},   # exit leg
    ]

    gws = extract_face_gateways(
        f_ways=minor_ways,
        allowed_skeleton_nids={1, 2, 3, 4},
        nodes_dict=nodes,
        cluster_radius_m=45.0,
    )
    by_nid = {g["node_id"]: g for g in gws}
    # Ulica A and Ulica B (30m apart) must both remain distinct; Ulica C's two legs merge into 1
    assert len(by_nid) == 3
    assert 1 in by_nid and 2 in by_nid
    assert by_nid[1] == {"node_id": 1, "can_enter_block": True, "can_exit_block": False}
    assert by_nid[2] == {"node_id": 2, "can_enter_block": True, "can_exit_block": True}
    c_nid = 3 if 3 in by_nid else 4
    assert by_nid[c_nid]["can_enter_block"] is True
    assert by_nid[c_nid]["can_exit_block"] is True


def test_split_minor_ways_at_skeleton():
    from scripts.data_prep.contract_network import split_minor_ways_at_skeleton

    ways = [{
        "id": 1,
        "name": "Przelotowa",
        "oneway": "no",
        "node_ids": [10, 20, 30, 40],
        "coords": [[17.0, 51.0], [17.001, 51.0], [17.002, 51.0], [17.003, 51.0]],
    }]
    split = split_minor_ways_at_skeleton(ways, skeleton_node_ids={20, 30})
    assert [w["node_ids"] for w in split] == [[10, 20], [20, 30], [30, 40]]


def test_connector_deduplication_and_external_entry_exclusion():
    # Two gateways (2 and 3, 10m apart -> merge into one INT_*) connect centroid C1
    # one-way into the block (can_enter_block=True, can_exit_block=False),
    # while node 1 is an external_entry that must reject any connector.
    toy_data = {
        "skeleton_nodes": {
            "1": [17.00000, 51.00000],
            "2": [17.00140, 51.00000],
            "3": [17.00154, 51.00000],  # ~10m east of 2
            "4": [17.00300, 51.00000],
        },
        "skeleton_ways": [
            {
                "id": 1, "name": "Arteria", "highway": "secondary", "rank": 4,
                "oneway": "no", "layer": 0, "node_ids": [1, 2, 3, 4],
                "coords": [
                    [17.00000, 51.00000], [17.00140, 51.00000],
                    [17.00154, 51.00000], [17.00300, 51.00000],
                ],
            }
        ],
        "centroids": [
            {"id": "centroid_1", "short_id": "C1", "lon": 17.00147, "lat": 51.00100}
        ],
        "external_entries": [
            {"id": "ext_1", "short_id": "E1", "node_id": 1, "node_ids": [1], "lon": 17.0, "lat": 51.0}
        ],
        "connectors": [
            {"from": "centroid_1", "to": 1, "can_enter_block": True, "can_exit_block": True},
            {"from": "centroid_1", "to": 2, "can_enter_block": True, "can_exit_block": False},
            {"from": "centroid_1", "to": 3, "can_enter_block": True, "can_exit_block": False},
        ],
        "traffic_signals": [],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=35.0, pocket_default_length_m=50.0)
    conn_edges = [e for e in graph["edges"] if e["highway"] == "connector"]
    # Only 1 directed connector (into CENTROID_C1) should exist; external_entry 1 rejected;
    # 2 merged gateways give lanes_count == 2 without parallel duplicate edges.
    assert len(conn_edges) == 1
    assert conn_edges[0]["to_node"] == "CENTROID_C1"
    assert conn_edges[0]["part_a"]["lanes_count"] == 2


def test_parallel_right_turn_slip_lane_merges_into_main_approach():
    # Road approaches intersection (node 3) from West (node 1) via diverge node 2.
    # At node 2 (outside cluster_radius_m=20m from node 3), a separate right-turn slip lane
    # splits off to the south (right side of W->E) and reconnects to the same intersection (node 3).
    # Both X->V edges must merge into one approach with 3 Part B lanes: ["left", "through", "right"],
    # and node 2 (now degree-2) should be contracted cleanly.
    toy_data = {
        "skeleton_nodes": {
            "1": [17.00000, 51.00000],
            "2": [17.00150, 51.00000],   # diverge ~105m east of 1
            "20": [17.00200, 50.99970],  # slip lane intermediate point bowing south (right)
            "3": [17.00250, 51.00000],   # main intersection ~70m east of 2
            "4": [17.00250, 51.00100],   # north arm
            "5": [17.00350, 51.00000],   # east arm
        },
        "skeleton_ways": [
            {
                "id": 10,
                "name": "Główna",
                "highway": "primary",
                "rank": 3,
                "oneway": "yes",
                "lanes": 2,
                "turn_lanes": "left|through",
                "maxspeed": "50",
                "layer": 0,
                "node_ids": [1, 2, 3],
                "coords": [
                    [17.00000, 51.00000],
                    [17.00150, 51.00000],
                    [17.00250, 51.00000],
                ],
            },
            {
                "id": 11,
                "name": "Główna prawoskręt",
                "highway": "primary_link",
                "rank": 3,
                "oneway": "yes",
                "lanes": 1,
                "turn_lanes": "right",
                "maxspeed": "40",
                "layer": 0,
                "node_ids": [2, 20, 3],
                "coords": [
                    [17.00150, 51.00000],
                    [17.00200, 50.99970],
                    [17.00250, 51.00000],
                ],
            },
            {
                "id": 12,
                "name": "Poprzeczna N",
                "highway": "primary",
                "rank": 3,
                "oneway": "yes",
                "lanes": 1,
                "maxspeed": "50",
                "layer": 0,
                "node_ids": [3, 4],
                "coords": [[17.00250, 51.00000], [17.00250, 51.00100]],
            },
            {
                "id": 13,
                "name": "Główna E",
                "highway": "primary",
                "rank": 3,
                "oneway": "yes",
                "lanes": 2,
                "maxspeed": "50",
                "layer": 0,
                "node_ids": [3, 5],
                "coords": [[17.00250, 51.00000], [17.00350, 51.00000]],
            },
        ],
        "centroids": [],
        "external_entries": [],
        "connectors": [],
        "traffic_signals": [3],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=20.0, pocket_default_length_m=50.0)
    nodes_by_id = {n["id"]: n for n in graph["nodes"]}

    # Find the main intersection node (at node 3 coords)
    junction = next(n for n in graph["nodes"] if len(n["outgoing_edge_ids"]) == 2)
    assert len(junction["incoming_edge_ids"]) == 1

    incoming_edge = next(e for e in graph["edges"] if e["id"] == junction["incoming_edge_ids"][0])
    assert incoming_edge["highway"] == "primary"
    assert incoming_edge["part_a"]["lanes_count"] == 2
    assert incoming_edge["part_b"]["lanes_count"] == 3
    assert incoming_edge["part_b"]["lane_turns"] == ["left", "through", "right"]
    # Diverge node 2 was contracted into a single edge from node 1 to node 3
    assert len(nodes_by_id) == 4
    assert len(graph["edges"]) == 3


def test_contract_network_filters_narrow_median_sliver_centroid():
    pytest.importorskip("shapely")
    from scripts.data_prep.contract_network import contract_network_planar_faces

    # Build a 600m long x 15m wide median strip between two carriageways (~9000 m2 > 5000 m2)
    # with a short 15m residential crossover inside it, PLUS a normal 150m x 150m residential block.
    nodes = {
        # Median strip (lon ~17.0000 to ~17.0085 -> ~600m, lat 51.00000 vs 51.000135 -> ~15m)
        1: (17.00000, 51.00000),
        2: (17.00400, 51.00000),
        3: (17.00850, 51.00000),
        4: (17.00850, 51.000135),
        5: (17.00400, 51.000135),
        6: (17.00000, 51.000135),
        # Normal residential block to the north (150m x 150m)
        7: (17.00000, 51.00150),
        8: (17.00400, 51.00150),
        9: (17.00200, 51.000135),
        10: (17.00200, 51.00150),
    }
    ways = [
        # Median strip boundary (dual carriageway)
        {"id": 1, "name": "Dwupasmowa", "highway": "primary", "rank": 3, "oneway": "yes", "node_ids": [1, 2, 3], "coords": [nodes[1], nodes[2], nodes[3]]},
        {"id": 2, "name": "Dwupasmowa", "highway": "primary", "rank": 3, "oneway": "yes", "node_ids": [4, 5, 6], "coords": [nodes[4], nodes[5], nodes[6]]},
        {"id": 3, "name": "Poprzeczna W", "highway": "secondary", "rank": 4, "oneway": "no", "node_ids": [1, 6, 7], "coords": [nodes[1], nodes[6], nodes[7]]},
        {"id": 4, "name": "Poprzeczna E", "highway": "secondary", "rank": 4, "oneway": "no", "node_ids": [3, 4], "coords": [nodes[3], nodes[4]]},
        # Normal block boundary
        {"id": 5, "name": "Północna", "highway": "secondary", "rank": 4, "oneway": "no", "node_ids": [7, 10, 8], "coords": [nodes[7], nodes[10], nodes[8]]},
        {"id": 6, "name": "Wschodnia", "highway": "secondary", "rank": 4, "oneway": "no", "node_ids": [5, 8], "coords": [nodes[5], nodes[8]]},
        # Short 15m crossover inside the median strip (should NOT create a centroid)
        {"id": 7, "name": "Zawrotka", "highway": "residential", "rank": 6, "oneway": "yes", "node_ids": [2, 5], "coords": [nodes[2], nodes[5]]},
        # Normal 150m residential street inside the normal block (SHOULD create 1 centroid)
        {"id": 8, "name": "Osiedlowa", "highway": "residential", "rank": 6, "oneway": "no", "node_ids": [9, 10], "coords": [nodes[9], nodes[10]]},
    ]

    result = contract_network_planar_faces(
        nodes=nodes,
        ways=ways,
        skeleton_cutoff="tertiary",
        minor_cutoff="residential",
        filter_lcc=False,
    )
    assert len(result["centroids"]) == 1
    assert result["centroids"][0]["internal_road_length_m"] >= 100.0


def test_wide_dual_carriageway_external_entry_merges_into_bidirectional_node():
    # Two one-way carriageways of an external entry spaced ~135m apart (> cluster_radius_m=35m)
    # must merge into a single bidirectional external_entry node (in=1, out=1) with no cul_de_sac.
    toy_data = {
        "skeleton_nodes": {
            "1": [17.00000, 51.00000],   # inbound entry end
            "2": [17.00200, 51.00000],   # interior junction inbound
            "3": [17.00200, 51.00120],   # interior junction outbound
            "4": [17.00000, 51.00120],   # outbound exit end (~133m north of node 1)
            "5": [17.00350, 51.00060],   # downstream node
        },
        "skeleton_ways": [
            {
                "id": 1, "name": "Trasa S5", "highway": "motorway", "rank": 1,
                "oneway": "yes", "lanes": 2, "maxspeed": "120", "layer": 0,
                "node_ids": [1, 2],
                "coords": [[17.00000, 51.00000], [17.00200, 51.00000]],
            },
            {
                "id": 2, "name": "Trasa S5", "highway": "motorway", "rank": 1,
                "oneway": "yes", "lanes": 2, "maxspeed": "120", "layer": 0,
                "node_ids": [3, 4],
                "coords": [[17.00200, 51.00120], [17.00000, 51.00120]],
            },
            {
                "id": 3, "name": "Poprzeczna", "highway": "primary", "rank": 3,
                "oneway": "no", "lanes": 1, "maxspeed": "50", "layer": 0,
                "node_ids": [2, 3, 5, 2],
                "coords": [
                    [17.00200, 51.00000],
                    [17.00200, 51.00120],
                    [17.00350, 51.00060],
                    [17.00200, 51.00000],
                ],
            },
        ],
        "centroids": [],
        "external_entries": [
            {
                "id": "external_entry_1",
                "short_id": "E1",
                "node_id": 1,
                "node_ids": [1, 4],
                "lon": 17.00000,
                "lat": 51.00060,
                "highway": "motorway",
                "name": "Trasa S5",
            }
        ],
        "connectors": [],
        "traffic_signals": [],
    }

    graph = build_simulation_graph(toy_data, cluster_radius_m=35.0, pocket_default_length_m=50.0)
    ext_nodes = [n for n in graph["nodes"] if n["type"] == "external_entry"]
    cul_de_sac_nodes = [n for n in graph["nodes"] if n["type"] == "cul_de_sac"]

    assert len(ext_nodes) == 1
    assert ext_nodes[0]["map_id"] == "E1"
    assert len(ext_nodes[0]["incoming_edge_ids"]) == 1
    assert len(ext_nodes[0]["outgoing_edge_ids"]) == 1
    assert len(cul_de_sac_nodes) == 0


def test_relax_uniform_turn_lanes_only_on_simplified_multi_exit_junctions():
    from scripts.data_prep.build_simulation_graph import relax_simplified_junction_lane_turns

    sim_nodes = {
        "INT_RB": {"id": "INT_RB", "outgoing_edge_ids": ["E_OUT1", "E_OUT2", "E_OUT3"]},
        "INT_SLIP": {"id": "INT_SLIP", "outgoing_edge_ids": ["E_SLIP_OUT"]},
        "INT_TJUNC": {"id": "INT_TJUNC", "outgoing_edge_ids": ["E_T1", "E_T2"]},
    }
    sim_edges = [
        # 1. Collapsed roundabout with 3 exits and degenerate ['right', 'right', 'right'] -> should relax to ['none']*3
        {
            "id": "E_IN_RB",
            "from_node": "INT_A",
            "to_node": "INT_RB",
            "highway": "secondary",
            "part_b": {"lanes_count": 3, "lane_turns": ["right", "right", "right"]},
        },
        # 2. Simplified junction with only 1 outgoing exit -> must keep ['right', 'right']
        {
            "id": "E_IN_SLIP",
            "from_node": "INT_B",
            "to_node": "INT_SLIP",
            "highway": "tertiary",
            "part_b": {"lanes_count": 2, "lane_turns": ["right", "right"]},
        },
        # 3. Legitimate T-junction exclusion ['left', 'right'] -> must stay ['left', 'right']
        {
            "id": "E_IN_TJUNC",
            "from_node": "INT_C",
            "to_node": "INT_TJUNC",
            "highway": "secondary",
            "part_b": {"lanes_count": 2, "lane_turns": ["left", "right"]},
        },
        {"id": "E_OUT1", "from_node": "INT_RB", "to_node": "INT_X1", "highway": "secondary"},
        {"id": "E_OUT2", "from_node": "INT_RB", "to_node": "INT_X2", "highway": "tertiary"},
        {"id": "E_OUT3", "from_node": "INT_RB", "to_node": "INT_X3", "highway": "tertiary"},
        {"id": "E_SLIP_OUT", "from_node": "INT_SLIP", "to_node": "INT_Y1", "highway": "tertiary"},
        {"id": "E_T1", "from_node": "INT_TJUNC", "to_node": "INT_Z1", "highway": "secondary"},
        {"id": "E_T2", "from_node": "INT_TJUNC", "to_node": "INT_Z2", "highway": "secondary"},
    ]

    relaxed = relax_simplified_junction_lane_turns(
        sim_nodes=sim_nodes,
        sim_edges=sim_edges,
        simplified_junction_cids={"INT_RB", "INT_SLIP", "INT_TJUNC"},
    )
    assert relaxed == 1
    assert sim_edges[0]["part_b"]["lane_turns"] == ["none", "none", "none"]
    assert sim_edges[1]["part_b"]["lane_turns"] == ["right", "right"]
    assert sim_edges[2]["part_b"]["lane_turns"] == ["left", "right"]


