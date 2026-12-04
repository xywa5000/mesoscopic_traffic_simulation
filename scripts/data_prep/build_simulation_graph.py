#!/usr/bin/env python3
"""
scripts/data_prep/build_simulation_graph.py

Transforms contracted topological network data into a full simulation-ready directed graph:
1. Clusters intersection nodes within a configurable radius (15-25m) on the same elevation layer.
   - Grade-separated interchanges (bridges/tunnels with layer != 0) are strictly kept separated.
   - Marks traffic signal control on intersection clusters (has_traffic_lights: bool).
2. Converts roadway links into directed edges with oneway resolution.
3. Splits each directed edge into:
   - Part A: Mid-block / upstream cruise segment (length, lanes).
   - Part B: Intersection approach / pocket segment (length, lanes, lane turn directions).
4. Computes azimuthal clockwise topology ordering for incident edges at every intersection.
5. Converts residential centroid connectors into bidirectional simulation edges.
6. Exports the final network to JSON and renders an informative visualization.

Usage:
    python scripts/data_prep/build_simulation_graph.py
    python scripts/data_prep/build_simulation_graph.py --cluster-radius 20.0 --plot-preview
"""

import os
import sys
import math
import json
import argparse
from pathlib import Path
from collections import defaultdict

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.utils.road_hierarchy import (
    CUTOFF_CHOICES,
    ROAD_HIERARCHY_LEVELS,
)

DEFAULT_INPUT = (
    PROJECT_ROOT / "data" / "processed" / "wroclaw_contracted_tertiary_residential.json"
)
DEFAULT_OUTPUT = (
    PROJECT_ROOT / "data" / "processed" / "wroclaw_simulation_network.json"
)
DEFAULT_PREVIEW = (
    PROJECT_ROOT / "data" / "outputs" / "wroclaw_simulation_network_preview.png"
)


def haversine_distance(lon1: float, lat1: float, lon2: float, lat2: float) -> float:
    """Distance in meters between two geographic coordinates."""
    r = 6371000.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = (math.sin(delta_phi / 2.0) ** 2 +
         math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2.0) ** 2)
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def polyline_length(coords: list) -> float:
    """Computes total length of a coordinate sequence in meters."""
    if len(coords) < 2:
        return 0.0
    total = 0.0
    for i in range(len(coords) - 1):
        total += haversine_distance(coords[i][0], coords[i][1], coords[i+1][0], coords[i+1][1])
    return total


def compute_bearing(lon1: float, lat1: float, lon2: float, lat2: float) -> float:
    """Computes compass bearing in degrees [0, 360) from point 1 to point 2."""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    delta_lambda = math.radians(lon2 - lon1)

    y = math.sin(delta_lambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(delta_lambda)
    deg = math.degrees(math.atan2(y, x))
    return (deg + 360.0) % 360.0


def parse_speed_limit(maxspeed_tag, highway_type: str) -> int:
    """Extracts speed limit in km/h or falls back to road hierarchy defaults."""
    if maxspeed_tag is not None:
        try:
            val_str = str(maxspeed_tag).strip().lower()
            if val_str.isdigit():
                return int(val_str)
            # Handle cases like "PL:urban" or "50 mph"
            for token in val_str.split():
                if token.isdigit():
                    return int(token)
        except Exception:
            pass

    # Polish urban/suburban defaults by highway class
    if highway_type in ("motorway", "motorway_link"):
        return 120
    elif highway_type in ("trunk", "trunk_link"):
        return 90
    elif highway_type in ("primary", "primary_link"):
        return 50
    elif highway_type in ("secondary", "secondary_link"):
        return 50
    elif highway_type in ("tertiary", "tertiary_link"):
        return 50
    return 50


def parse_lanes_count(lanes_tag, highway_type: str, is_oneway: bool) -> int:
    """Extracts lanes count or falls back to highway defaults."""
    if lanes_tag is not None:
        try:
            val_str = str(lanes_tag).strip()
            if val_str.isdigit():
                return max(1, int(val_str))
        except Exception:
            pass

    if highway_type in ("motorway", "motorway_link"):
        return 2 if is_oneway else 4
    elif highway_type in ("trunk", "primary"):
        return 2 if is_oneway else 2
    return 1


def generate_default_lane_turns(lanes_count: int) -> list:
    """Generates standard turn assignment heuristic for approach pockets."""
    if lanes_count <= 1:
        return ["through"]
    elif lanes_count == 2:
        return ["left;through", "through;right"]
    elif lanes_count == 3:
        return ["left", "through", "through;right"]
    elif lanes_count == 4:
        return ["left", "through", "through", "right"]
    else:
        # 5+ lanes
        turns = ["left"] + ["through"] * (lanes_count - 2) + ["right"]
        return turns


def cluster_intersection_nodes(
    candidate_node_ids: set,
    nodes_coords: dict,
    node_layers: dict,
    traffic_signal_nids: set,
    cluster_radius_m: float = 20.0,
    max_cluster_diameter_m: float = None,
):
    """
    Clusters candidate intersection nodes into logical junctions using bounded-diameter
    agglomerative merging on spatial grid indexing:
    - Nodes are only grouped if centroid distance <= cluster_radius_m,
    - Resulting cluster diameter <= max_cluster_diameter_m (default 1.8 * cluster_radius_m,
      preventing runaway chaining along dense streets),
    - AND they share the EXACT same elevation layer.
    """
    if max_cluster_diameter_m is None:
        max_cluster_diameter_m = max(cluster_radius_m, 1.8 * cluster_radius_m)

    cell_size_deg = max(0.0001, cluster_radius_m / 111000.0)
    grid = defaultdict(list)

    valid_nids = []
    for nid in candidate_node_ids:
        if nid not in nodes_coords:
            continue
        valid_nids.append(nid)
        lon, lat = nodes_coords[nid]
        layer = node_layers.get(nid, 0)
        gx = int(lon / cell_size_deg)
        gy = int(lat / cell_size_deg)
        grid[(layer, gx, gy)].append(nid)

    # Collect all same-layer candidate pairs within cluster_radius_m
    pairs = []
    for nid_a in valid_nids:
        lon_a, lat_a = nodes_coords[nid_a]
        layer_a = node_layers.get(nid_a, 0)
        gx = int(lon_a / cell_size_deg)
        gy = int(lat_a / cell_size_deg)

        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                cell_key = (layer_a, gx + dx, gy + dy)
                if cell_key not in grid:
                    continue
                for nid_b in grid[cell_key]:
                    if (type(nid_a).__name__, str(nid_a)) >= (type(nid_b).__name__, str(nid_b)):
                        continue
                    lon_b, lat_b = nodes_coords[nid_b]
                    d = haversine_distance(lon_a, lat_a, lon_b, lat_b)
                    if d <= cluster_radius_m:
                        pairs.append((d, nid_a, nid_b))

    pairs.sort(key=lambda item: item[0])

    parent = {nid: nid for nid in valid_nids}
    members = {nid: [nid] for nid in valid_nids}
    centroids = {nid: nodes_coords[nid] for nid in valid_nids}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for _, a, b in pairs:
        ra = find(a)
        rb = find(b)
        if ra == rb:
            continue

        ca = centroids[ra]
        cb = centroids[rb]
        if haversine_distance(ca[0], ca[1], cb[0], cb[1]) > cluster_radius_m:
            continue

        # Enforce maximum cluster diameter so divided intersections merge without chaining streets
        ma = members[ra]
        mb = members[rb]
        exceeds_diameter = False
        for na in ma:
            la, lta = nodes_coords[na]
            for nb in mb:
                lb, ltb = nodes_coords[nb]
                if haversine_distance(la, lta, lb, ltb) > max_cluster_diameter_m:
                    exceeds_diameter = True
                    break
            if exceeds_diameter:
                break

        if exceeds_diameter:
            continue

        if len(ma) < len(mb):
            ra, rb = rb, ra
            ma, mb = mb, ma

        parent[rb] = ra
        ma.extend(mb)
        del members[rb]
        del centroids[rb]
        centroids[ra] = (
            sum(nodes_coords[n][0] for n in ma) / len(ma),
            sum(nodes_coords[n][1] for n in ma) / len(ma),
        )

    clusters = []
    for root in valid_nids:
        if parent[root] != root:
            continue
        group = members[root]
        avg_lon, avg_lat = centroids[root]
        layer_a = node_layers.get(group[0], 0)
        has_signals = any(n in traffic_signal_nids for n in group)
        clusters.append({
            "member_node_ids": group,
            "layer": layer_a,
            "lon": avg_lon,
            "lat": avg_lat,
            "has_traffic_lights": has_signals,
        })

    return clusters


def contract_transit_nodes(
    sim_nodes: dict,
    sim_edges: list,
    pocket_default_length_m: float = 50.0,
) -> list:
    """
    Simplifies the graph by contracting degree-2 transit nodes (consecutive segments along
    the same roadway with no junction, branch, or traffic light):
    - Sums total lengths: L_new = L_in + L_out
    - Merges polylines: coords_in[:-1] + coords_out
    - Re-partitions the merged edge into Part A (cruise) and Part B (approach into destination)
    - Removes intermediate transit nodes from the graph
    """
    edges_by_id = {e["id"]: e for e in sim_edges}
    edge_counter = len(sim_edges) + 100000

    changed = True
    iterations = 0
    total_contracted = 0

    while changed and iterations < 30:
        changed = False
        iterations += 1
        candidate_nids = list(sim_nodes.keys())

        for nid in candidate_nids:
            if nid not in sim_nodes:
                continue

            node = sim_nodes[nid]
            if node["type"] in ("external_entry", "centroid"):
                continue

            inc = node["incoming_edge_ids"]
            out = node["outgoing_edge_ids"]

            # Case 1: Pure 1-way transit (1 incoming, 1 outgoing)
            if len(inc) == 1 and len(out) == 1:
                e_in_id = inc[0]
                e_out_id = out[0]
                if e_in_id not in edges_by_id or e_out_id not in edges_by_id:
                    continue
                e_in = edges_by_id[e_in_id]
                e_out = edges_by_id[e_out_id]

                u = e_in["from_node"]
                w = e_out["to_node"]

                if u == nid or w == nid or u == w:
                    continue  # Avoid self-loops
                if e_in.get("highway") == "connector" or e_out.get("highway") == "connector":
                    continue  # Keep connectors to centroids distinct
                if e_in.get("highway") != e_out.get("highway"):
                    continue  # Keep boundaries between different road ranks

                # Merge e_in (u -> nid) and e_out (nid -> w) into e_new (u -> w)
                edge_counter += 1
                new_edge_id = f"EDGE_M_{edge_counter}_{u}_{w}"
                total_len = round(e_in["total_length_m"] + e_out["total_length_m"], 1)
                new_coords = e_in["coords"][:-1] + e_out["coords"]

                # Part A and Part B partitioning for the merged link:
                part_b_len = min(pocket_default_length_m, 0.5 * total_len)
                part_a_len = max(0.0, total_len - part_b_len)

                # Part B takes the approach properties of e_out (leading directly to w)
                part_b_lanes = e_out["part_b"]["lanes_count"]
                part_b_turns = e_out["part_b"]["lane_turns"]
                part_a_lanes = e_in["part_a"]["lanes_count"]

                new_edge = {
                    "id": new_edge_id,
                    "from_node": u,
                    "to_node": w,
                    "name": e_out.get("name") or e_in.get("name"),
                    "highway": e_in.get("highway"),
                    "speed_limit_kmh": e_in["speed_limit_kmh"],
                    "total_length_m": total_len,
                    "part_a": {
                        "length_m": round(part_a_len, 1),
                        "lanes_count": part_a_lanes,
                    },
                    "part_b": {
                        "length_m": round(part_b_len, 1),
                        "lanes_count": part_b_lanes,
                        "lane_turns": part_b_turns,
                    },
                    "coords": new_coords,
                }

                # Update node u
                if u in sim_nodes:
                    sim_nodes[u]["outgoing_edge_ids"] = [
                        new_edge_id if eid == e_in_id else eid
                        for eid in sim_nodes[u]["outgoing_edge_ids"]
                    ]

                # Update node w
                if w in sim_nodes:
                    sim_nodes[w]["incoming_edge_ids"] = [
                        new_edge_id if eid == e_out_id else eid
                        for eid in sim_nodes[w]["incoming_edge_ids"]
                    ]

                # Remove old edges, add new edge
                del edges_by_id[e_in_id]
                del edges_by_id[e_out_id]
                edges_by_id[new_edge_id] = new_edge

                # Delete transit node
                del sim_nodes[nid]
                changed = True
                total_contracted += 1
                continue

            # Case 2: 2-way transit between exactly 2 neighbors u and w
            if len(inc) == 2 and len(out) == 2:
                inc_edges = [edges_by_id.get(eid) for eid in inc if eid in edges_by_id]
                out_edges = [edges_by_id.get(eid) for eid in out if eid in edges_by_id]
                if len(inc_edges) != 2 or len(out_edges) != 2:
                    continue

                u_candidates = {e["from_node"] for e in inc_edges}
                w_candidates = {e["to_node"] for e in out_edges}

                if u_candidates != w_candidates or len(u_candidates) != 2:
                    continue

                u, w = list(u_candidates)
                if u == nid or w == nid or u == w:
                    continue

                e_u_nid = next((e for e in inc_edges if e["from_node"] == u), None)
                e_w_nid = next((e for e in inc_edges if e["from_node"] == w), None)
                e_nid_w = next((e for e in out_edges if e["to_node"] == w), None)
                e_nid_u = next((e for e in out_edges if e["to_node"] == u), None)

                if not (e_u_nid and e_w_nid and e_nid_w and e_nid_u):
                    continue

                if e_u_nid.get("highway") == "connector" or e_w_nid.get("highway") == "connector":
                    continue
                if e_u_nid.get("highway") != e_nid_w.get("highway"):
                    continue

                # Merge u -> nid -> w into u -> w
                edge_counter += 1
                new_uw_id = f"EDGE_M_{edge_counter}_{u}_{w}"
                total_len_uw = round(e_u_nid["total_length_m"] + e_nid_w["total_length_m"], 1)
                coords_uw = e_u_nid["coords"][:-1] + e_nid_w["coords"]
                pb_uw = min(pocket_default_length_m, 0.5 * total_len_uw)
                pa_uw = max(0.0, total_len_uw - pb_uw)

                new_edge_uw = {
                    "id": new_uw_id,
                    "from_node": u,
                    "to_node": w,
                    "name": e_nid_w.get("name") or e_u_nid.get("name"),
                    "highway": e_u_nid.get("highway"),
                    "speed_limit_kmh": e_u_nid["speed_limit_kmh"],
                    "total_length_m": total_len_uw,
                    "part_a": {
                        "length_m": round(pa_uw, 1),
                        "lanes_count": e_u_nid["part_a"]["lanes_count"],
                    },
                    "part_b": {
                        "length_m": round(pb_uw, 1),
                        "lanes_count": e_nid_w["part_b"]["lanes_count"],
                        "lane_turns": e_nid_w["part_b"]["lane_turns"],
                    },
                    "coords": coords_uw,
                }

                # Merge w -> nid -> u into w -> u
                edge_counter += 1
                new_wu_id = f"EDGE_M_{edge_counter}_{w}_{u}"
                total_len_wu = round(e_w_nid["total_length_m"] + e_nid_u["total_length_m"], 1)
                coords_wu = e_w_nid["coords"][:-1] + e_nid_u["coords"]
                pb_wu = min(pocket_default_length_m, 0.5 * total_len_wu)
                pa_wu = max(0.0, total_len_wu - pb_wu)

                new_edge_wu = {
                    "id": new_wu_id,
                    "from_node": w,
                    "to_node": u,
                    "name": e_nid_u.get("name") or e_w_nid.get("name"),
                    "highway": e_w_nid.get("highway"),
                    "speed_limit_kmh": e_w_nid["speed_limit_kmh"],
                    "total_length_m": total_len_wu,
                    "part_a": {
                        "length_m": round(pa_wu, 1),
                        "lanes_count": e_w_nid["part_a"]["lanes_count"],
                    },
                    "part_b": {
                        "length_m": round(pb_wu, 1),
                        "lanes_count": e_nid_u["part_b"]["lanes_count"],
                        "lane_turns": e_nid_u["part_b"]["lane_turns"],
                    },
                    "coords": coords_wu,
                }

                # Update node u
                if u in sim_nodes:
                    sim_nodes[u]["outgoing_edge_ids"] = [
                        new_uw_id if eid == e_u_nid["id"] else eid
                        for eid in sim_nodes[u]["outgoing_edge_ids"]
                    ]
                    sim_nodes[u]["incoming_edge_ids"] = [
                        new_wu_id if eid == e_nid_u["id"] else eid
                        for eid in sim_nodes[u]["incoming_edge_ids"]
                    ]

                # Update node w
                if w in sim_nodes:
                    sim_nodes[w]["incoming_edge_ids"] = [
                        new_uw_id if eid == e_nid_w["id"] else eid
                        for eid in sim_nodes[w]["incoming_edge_ids"]
                    ]
                    sim_nodes[w]["outgoing_edge_ids"] = [
                        new_wu_id if eid == e_w_nid["id"] else eid
                        for eid in sim_nodes[w]["outgoing_edge_ids"]
                    ]

                # Clean up old edges
                del edges_by_id[e_u_nid["id"]]
                del edges_by_id[e_nid_w["id"]]
                del edges_by_id[e_w_nid["id"]]
                del edges_by_id[e_nid_u["id"]]

                edges_by_id[new_uw_id] = new_edge_uw
                edges_by_id[new_wu_id] = new_edge_wu

                del sim_nodes[nid]
                changed = True
                total_contracted += 1
                continue

    print(f"[+] Degree-2 transit contraction: merged and removed {total_contracted:,} redundant transit nodes in {iterations} passes.")
    return list(edges_by_id.values())


def classify_node_types(sim_nodes: dict, edges_list: list):
    """
    Assigns realistic functional transportation types to remaining network nodes:
    - signalized_intersection: Controlled by traffic signals
    - merge_diverge: Grade-separated motorway / trunk slip ramp merges and diverges
    - priority_intersection: At-grade multi-branch intersection with priority rules
    - external_entry: Metropolitan cordon entry corridor
    - centroid: Residential district traffic generation centroid
    - cul_de_sac: Dead-end or turnaround point
    """
    edges_by_id = {e["id"]: e for e in edges_list}

    for nid, node in sim_nodes.items():
        if node["type"] in ("external_entry", "centroid"):
            continue

        incident_eids = node["incoming_edge_ids"] + node["outgoing_edge_ids"]
        incident_edges = [edges_by_id[eid] for eid in incident_eids if eid in edges_by_id]
        hw_classes = {e.get("highway") for e in incident_edges}

        # Check if connected to motorway / trunk infrastructure
        has_motorway = any(h in ("motorway", "motorway_link", "trunk", "trunk_link") for h in hw_classes)
        distinct_neighbors = set()
        for e in incident_edges:
            distinct_neighbors.add(e["from_node"] if e["to_node"] == nid else e["to_node"])

        if node.get("has_traffic_lights"):
            if len(distinct_neighbors) == 2:
                # Straight-road pedestrian crossing / uncontracted split, not an intersection
                node["has_traffic_lights"] = False
            else:
                node["type"] = "signalized_intersection"
                continue

        if has_motorway and len(distinct_neighbors) >= 2:
            node["type"] = "merge_diverge"
        elif len(distinct_neighbors) >= 3:
            node["type"] = "priority_intersection"
        elif len(distinct_neighbors) <= 1:
            node["type"] = "cul_de_sac"
        else:
            node["type"] = "transit_node"


def recompute_clockwise_topology(sim_nodes: dict, edges_list: list):
    """Recomputes azimuthal clockwise topology ordering for incident edges at every node."""
    edges_by_id = {e["id"]: e for e in edges_list}

    for nid, node in sim_nodes.items():
        bearings = {}
        for eid in node["outgoing_edge_ids"]:
            if eid in edges_by_id:
                coords = edges_by_id[eid]["coords"]
                if len(coords) >= 2:
                    bearings[eid] = compute_bearing(coords[0][0], coords[0][1], coords[1][0], coords[1][1])

        for eid in node["incoming_edge_ids"]:
            if eid in edges_by_id:
                coords = edges_by_id[eid]["coords"]
                if len(coords) >= 2:
                    bearings[eid] = compute_bearing(coords[-1][0], coords[-1][1], coords[-2][0], coords[-2][1])

        node["topology_clockwise"] = sorted(bearings.keys(), key=lambda k: bearings[k])
        node["_incident_bearings"] = bearings


def _parse_oneway_flags(way: dict) -> tuple[bool, bool]:
    """Determines (is_oneway, is_reverse) from OSM way tags."""
    hw = way.get("highway", "primary")
    oneway_val = str(way.get("oneway", "")).strip().lower()

    if oneway_val in ("yes", "1", "true"):
        return True, False
    if oneway_val in ("-1", "reverse"):
        return True, True
    if hw in ("motorway", "motorway_link"):
        return (oneway_val != "no"), False
    return False, False


def snap_traffic_signals_to_junctions(
    skeleton_ways: list,
    candidate_nids: set,
    nodes_coords: dict,
    traffic_signal_nids: set,
    signal_snap_radius_m: float = 45.0,
    target_nids: set = None,
) -> set:
    """
    Propagates OSM approach traffic_signal nodes (typically mapped at stop lines
    15-45m before an intersection) along their roadway segment to the controlled
    junction node:
    - On one-way segments, snaps strictly to the downstream endpoint (within radius).
    - On two-way segments, snaps to the closer endpoint (within radius).
    - If target_nids is provided, snaps only onto nodes in target_nids (true junctions).
    """
    if not traffic_signal_nids or signal_snap_radius_m <= 0.0:
        return set(traffic_signal_nids)

    allowed_targets = candidate_nids if target_nids is None else target_nids
    snapped = set(traffic_signal_nids)

    for w in skeleton_ways:
        nids = w.get("node_ids", [])
        if len(nids) < 2:
            continue

        is_oneway, is_reverse = _parse_oneway_flags(w)
        sub_nids = [nids[0]]

        for i in range(1, len(nids)):
            nid = nids[i]
            sub_nids.append(nid)

            if nid in candidate_nids or i == len(nids) - 1:
                u_nid, v_nid = sub_nids[0], sub_nids[-1]
                u_coord = nodes_coords.get(u_nid)
                v_coord = nodes_coords.get(v_nid)

                for sn in sub_nids:
                    if sn not in traffic_signal_nids:
                        continue
                    sn_coord = nodes_coords.get(sn)
                    if not sn_coord:
                        continue

                    du = haversine_distance(sn_coord[0], sn_coord[1], u_coord[0], u_coord[1]) if u_coord else float("inf")
                    dv = haversine_distance(sn_coord[0], sn_coord[1], v_coord[0], v_coord[1]) if v_coord else float("inf")

                    if is_oneway and not is_reverse:
                        if dv <= signal_snap_radius_m and v_nid in allowed_targets:
                            snapped.add(v_nid)
                    elif is_oneway and is_reverse:
                        if du <= signal_snap_radius_m and u_nid in allowed_targets:
                            snapped.add(u_nid)
                    else:
                        if du <= dv and du <= signal_snap_radius_m and u_nid in allowed_targets:
                            snapped.add(u_nid)
                        elif dv < du and dv <= signal_snap_radius_m and v_nid in allowed_targets:
                            snapped.add(v_nid)

                sub_nids = [nid]

    return snapped


def build_simulation_graph(
    contracted_data: dict,
    cluster_radius_m: float = 35.0,
    pocket_default_length_m: float = 50.0,
    signal_snap_radius_m: float = 45.0,
) -> dict:
    """
    Main transformation pipeline:
    Contracted Network JSON -> Simulation-Ready Directed Graph JSON
    """
    skeleton_ways = contracted_data.get("skeleton_ways", [])
    raw_nodes = contracted_data.get("skeleton_nodes", {})
    centroids = contracted_data.get("centroids", [])
    ext_entries = contracted_data.get("external_entries", [])
    connectors = contracted_data.get("connectors", [])
    traffic_signal_set = set(contracted_data.get("traffic_signals", []))

    # Convert nodes dict keys to int if necessary
    nodes_coords = {}
    for k, v in raw_nodes.items():
        try:
            nodes_coords[int(k)] = (float(v[0]), float(v[1]))
        except Exception:
            nodes_coords[k] = (float(v[0]), float(v[1]))

    # Map node layers based on ways
    # Map node layers and identify junctions:
    # A junction is any way endpoint, or any node shared across multiple ways
    node_layers = {}
    node_way_count = defaultdict(int)
    node_highway_types = defaultdict(set)
    skeleton_adj = defaultdict(set)
    way_endpoints = set()

    for w in skeleton_ways:
        layer = w.get("layer", 1 if w.get("is_bridge", False) else 0)
        hw = w.get("highway")
        nids = w["node_ids"]
        if nids:
            way_endpoints.add(nids[0])
            way_endpoints.add(nids[-1])
        for i, nid in enumerate(nids):
            node_layers[nid] = max(node_layers.get(nid, 0), layer)
            node_way_count[nid] += 1
            if hw:
                node_highway_types[nid].add(hw)
            if i + 1 < len(nids):
                skeleton_adj[nid].add(nids[i + 1])
                skeleton_adj[nids[i + 1]].add(nid)

    true_junction_nids = {nid for nid, nbrs in skeleton_adj.items() if len(nbrs) >= 3}

    # Candidate nodes for intersection clustering:
    # 1. Way endpoints
    # 2. Nodes shared by 2 or more ways (crossing / branch)
    # 3. Gateways connected to residential centroids
    # 4. External entries
    candidate_nids = set(way_endpoints)
    for nid, count in node_way_count.items():
        if count >= 2:
            candidate_nids.add(nid)

    for c in connectors:
        gw_nid = c.get("to") or c.get("gateway_node_id")
        if gw_nid is not None:
            candidate_nids.add(gw_nid)

    for e in ext_entries:
        if "node_ids" in e:
            candidate_nids.update(e["node_ids"])
        elif "node_id" in e:
            candidate_nids.add(e["node_id"])

    snapped_signal_set = snap_traffic_signals_to_junctions(
        skeleton_ways=skeleton_ways,
        candidate_nids=candidate_nids,
        nodes_coords=nodes_coords,
        traffic_signal_nids=traffic_signal_set,
        signal_snap_radius_m=signal_snap_radius_m,
        target_nids=true_junction_nids,
    )
    print(
        f"[*] Snapped OSM traffic signals along approaches (radius={signal_snap_radius_m}m): "
        f"{len(traffic_signal_set):,} raw -> {len(snapped_signal_set & candidate_nids):,} junction nodes."
    )

    print(f"[*] Clustering {len(candidate_nids):,} candidate junction nodes (radius={cluster_radius_m}m)...")
    clusters = cluster_intersection_nodes(
        candidate_node_ids=candidate_nids,
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids=snapped_signal_set,
        cluster_radius_m=cluster_radius_m,
    )
    print(f"[+] Formed {len(clusters):,} consolidated intersection junctions.")

    # Create node mapping: raw node_id -> intersection node_id
    node_to_cluster_id = {}
    sim_nodes = {}

    for idx, cl in enumerate(clusters):
        cid = f"INT_{idx + 1}"
        for nid in cl["member_node_ids"]:
            node_to_cluster_id[nid] = cid

        sim_nodes[cid] = {
            "id": cid,
            "type": "intersection",
            "has_traffic_lights": cl["has_traffic_lights"],
            "layer": cl["layer"],
            "coords": [round(cl["lon"], 7), round(cl["lat"], 7)],
            "incoming_edge_ids": [],
            "outgoing_edge_ids": [],
            "topology_clockwise": [],
            "_incident_bearings": {},  # edge_id -> angle
        }

    # Add external entry nodes (E1..Em)
    ext_entry_mapping = {}
    for idx, e in enumerate(ext_entries):
        eid = e.get("short_id", f"E{idx + 1}")
        # Find which cluster it maps to, or create dedicated entry node
        member_nids = e.get("node_ids", [])
        mapped_cluster = None
        for mn in member_nids:
            if mn in node_to_cluster_id:
                mapped_cluster = node_to_cluster_id[mn]
                break

        if mapped_cluster:
            sim_nodes[mapped_cluster]["type"] = "external_entry"
            sim_nodes[mapped_cluster]["map_id"] = eid
            sim_nodes[mapped_cluster]["name"] = e.get("name")
            sim_nodes[mapped_cluster]["ref"] = e.get("ref")
            ext_entry_mapping[eid] = mapped_cluster
        else:
            cid = f"ENTRY_{eid}"
            sim_nodes[cid] = {
                "id": cid,
                "type": "external_entry",
                "map_id": eid,
                "name": e.get("name"),
                "ref": e.get("ref"),
                "has_traffic_lights": False,
                "layer": 0,
                "coords": [round(e["lon"], 7), round(e["lat"], 7)],
                "incoming_edge_ids": [],
                "outgoing_edge_ids": [],
                "topology_clockwise": [],
                "_incident_bearings": {},
            }
            ext_entry_mapping[eid] = cid
            for mn in member_nids:
                node_to_cluster_id[mn] = cid

    # Add centroid nodes (C1..Cn)
    centroid_node_ids = {}
    for c in centroids:
        cid_key = c.get("id") or f"centroid_{c.get('centroid_id')}"
        map_id = c.get("short_id") or c.get("map_id") or cid_key
        centroid_id_str = f"CENTROID_{map_id}"
        centroid_node_ids[cid_key] = centroid_id_str

        sim_nodes[centroid_id_str] = {
            "id": centroid_id_str,
            "type": "centroid",
            "map_id": map_id,
            "has_traffic_lights": False,
            "layer": 0,
            "coords": [round(c["lon"], 7), round(c["lat"], 7)],
            "incoming_edge_ids": [],
            "outgoing_edge_ids": [],
            "topology_clockwise": [],
            "_incident_bearings": {},
        }

    # Extract directed edges from skeleton ways
    sim_edges = []
    edge_counter = 0

    def add_directed_edge(
        u: str,
        v: str,
        coords: list,
        speed_limit: int,
        lanes_count: int,
        turn_lanes_tag: str,
        highway_class: str,
        road_name: str,
    ):
        nonlocal edge_counter
        if u == v or len(coords) < 2:
            return

        edge_counter += 1
        edge_id = f"EDGE_{edge_counter}_{u}_{v}"
        total_len = polyline_length(coords)
        if total_len < 0.5:
            return  # skip sub-meter artifacts

        # Part A / Part B partition
        part_b_len = min(pocket_default_length_m, 0.5 * total_len)
        part_a_len = max(0.0, total_len - part_b_len)

        # Parse or generate turn directions for approach Part B
        if turn_lanes_tag:
            tokens = [t.strip() for t in str(turn_lanes_tag).split("|") if t.strip()]
            lanes_b = max(1, len(tokens))
            lane_turns = tokens
        else:
            lanes_b = lanes_count
            lane_turns = generate_default_lane_turns(lanes_b)

        edge_obj = {
            "id": edge_id,
            "from_node": u,
            "to_node": v,
            "name": road_name,
            "highway": highway_class,
            "speed_limit_kmh": speed_limit,
            "total_length_m": round(total_len, 1),
            "part_a": {
                "length_m": round(part_a_len, 1),
                "lanes_count": lanes_count,
            },
            "part_b": {
                "length_m": round(part_b_len, 1),
                "lanes_count": lanes_b,
                "lane_turns": lane_turns,
            },
            "coords": coords,
        }
        sim_edges.append(edge_obj)

        # Register edge in incident nodes
        sim_nodes[u]["outgoing_edge_ids"].append(edge_id)
        sim_nodes[v]["incoming_edge_ids"].append(edge_id)

        # Compute departure bearing from u and arrival bearing to v
        bearing_out = compute_bearing(coords[0][0], coords[0][1], coords[1][0], coords[1][1])
        bearing_in = compute_bearing(coords[-1][0], coords[-1][1], coords[-2][0], coords[-2][1])

        sim_nodes[u]["_incident_bearings"][edge_id] = bearing_out
        sim_nodes[v]["_incident_bearings"][edge_id] = bearing_in

    print(f"[*] Building directed simulation edges from {len(skeleton_ways):,} skeleton ways...")

    for w in skeleton_ways:
        hw = w.get("highway", "primary")
        name = w.get("name")
        nids = w["node_ids"]
        coords = w["coords"]
        maxspeed_val = w.get("maxspeed")
        lanes_val = w.get("lanes")
        turn_lanes_fwd = w.get("turn_lanes")
        turn_lanes_bwd = w.get("turn_lanes_backward")

        is_oneway, is_reverse = _parse_oneway_flags(w)

        speed_limit = parse_speed_limit(maxspeed_val, hw)
        lanes_count = parse_lanes_count(lanes_val, hw, is_oneway)

        # Slice way into sub-segments between junction nodes
        sub_nids = [nids[0]]
        sub_coords = [coords[0]]

        for i in range(1, len(nids)):
            sub_nids.append(nids[i])
            sub_coords.append(coords[i])

            nid = nids[i]
            if nid in node_to_cluster_id or i == len(nids) - 1:
                # Segment boundary reached
                u_nid = sub_nids[0]
                v_nid = sub_nids[-1]

                u_cluster = node_to_cluster_id.get(u_nid)
                v_cluster = node_to_cluster_id.get(v_nid)

                if u_cluster and v_cluster and u_cluster != v_cluster:
                    if not is_reverse:
                        add_directed_edge(
                            u=u_cluster,
                            v=v_cluster,
                            coords=sub_coords,
                            speed_limit=speed_limit,
                            lanes_count=lanes_count,
                            turn_lanes_tag=turn_lanes_fwd,
                            highway_class=hw,
                            road_name=name,
                        )
                    if not is_oneway or is_reverse:
                        # Add reverse directed edge
                        rev_coords = list(reversed(sub_coords))
                        rev_turn_lanes = turn_lanes_bwd if not is_reverse else (turn_lanes_bwd or turn_lanes_fwd)
                        add_directed_edge(
                            u=v_cluster,
                            v=u_cluster,
                            coords=rev_coords,
                            speed_limit=speed_limit,
                            lanes_count=lanes_count,
                            turn_lanes_tag=rev_turn_lanes,
                            highway_class=hw,
                            road_name=name,
                        )

                # Reset sub-segment
                sub_nids = [nid]
                sub_coords = [coords[i]]

    # Connect residential centroids via radial connector edges
    print(f"[*] Integrating {len(connectors):,} residential centroid connectors...")
    filtered_motorway_connectors = 0

    for c in connectors:
        c_from = c.get("from")
        gw_nid = c.get("to") or c.get("gateway_node_id")

        # Access control rule: residential centroids CANNOT connect directly to motorways/freeways!
        hw_types = node_highway_types.get(gw_nid, set())
        if hw_types and all(h in ("motorway", "motorway_link") for h in hw_types):
            filtered_motorway_connectors += 1
            continue

        cid_str = centroid_node_ids.get(c_from)
        gw_cluster = node_to_cluster_id.get(gw_nid)

        if cid_str and gw_cluster and cid_str in sim_nodes and gw_cluster in sim_nodes:
            c_coords = sim_nodes[cid_str]["coords"]
            gw_coords = sim_nodes[gw_cluster]["coords"]
            conn_coords = [c_coords, gw_coords]

            # Bi-directional flow between neighborhood centroid and arterial gateway
            add_directed_edge(
                u=cid_str,
                v=gw_cluster,
                coords=conn_coords,
                speed_limit=30,
                lanes_count=1,
                turn_lanes_tag=None,
                highway_class="connector",
                road_name="Łącznik osiedlowy",
            )
            add_directed_edge(
                u=gw_cluster,
                v=cid_str,
                coords=list(reversed(conn_coords)),
                speed_limit=30,
                lanes_count=1,
                turn_lanes_tag=None,
                highway_class="connector",
                road_name="Łącznik osiedlowy",
            )

    if filtered_motorway_connectors > 0:
        print(f"[-] Access control filter: removed {filtered_motorway_connectors} illegal connectors leading directly into motorways/freeways.")

    # Contract degree-2 transit nodes (consecutive 1-in-1-out or 2-way segments without junctions)
    print(f"[*] Contracting degree-2 transit nodes and unifying continuous segments...")
    sim_edges = contract_transit_nodes(
        sim_nodes=sim_nodes,
        sim_edges=sim_edges,
        pocket_default_length_m=pocket_default_length_m,
    )

    # Classify realistic functional node types (signals, merge/diverge, priority, entries, centroids)
    print("[*] Classifying realistic transportation node types...")
    classify_node_types(sim_nodes=sim_nodes, edges_list=sim_edges)

    # Calculate clockwise azimuthal topology for every node
    print("[*] Computing azimuthal clockwise topology for intersection nodes...")
    recompute_clockwise_topology(sim_nodes=sim_nodes, edges_list=sim_edges)

    # Filter active nodes (with at least one incoming or outgoing edge)
    active_nodes = [
        n for n in sim_nodes.values()
        if (len(n["incoming_edge_ids"]) > 0 or len(n["outgoing_edge_ids"]) > 0)
    ]

    print(f"[+] Simulation graph finalized: {len(active_nodes):,} active nodes, {len(sim_edges):,} directed edges.")

    # Export structure matching our approved JSON specification
    output_dict = {
        "metadata": {
            "network_name": "wroclaw_simulation_network",
            "cluster_radius_m": cluster_radius_m,
            "default_pocket_length_m": pocket_default_length_m,
            "total_nodes": len(active_nodes),
            "total_edges": len(sim_edges),
            "signalized_intersections": sum(1 for n in active_nodes if n["type"] == "signalized_intersection"),
            "priority_intersections": sum(1 for n in active_nodes if n["type"] == "priority_intersection"),
            "motorway_junctions_merge_diverge": sum(1 for n in active_nodes if n["type"] == "merge_diverge"),
            "total_external_entries": sum(1 for n in active_nodes if n["type"] == "external_entry"),
            "total_centroids": sum(1 for n in active_nodes if n["type"] == "centroid"),
        },
        "nodes": active_nodes,
        "edges": sim_edges,
        "external_entries": ext_entries,
        "centroids": centroids,
    }
    return output_dict


def plot_simulation_graph_preview(graph_data: dict, output_path: Path):
    """
    Renders high-resolution visual preview of the finalized simulation graph:
    - Directed edges with hierarchy styling.
    - Highlighted Part B approach pockets near junctions.
    - Signalized vs non-signalized junctions.
    - Centroids and external entry gates.
    """
    import matplotlib
    if not os.environ.get("DISPLAY"):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D

    print(f"[*] Rendering simulation network preview -> {output_path}...")
    fig, ax = plt.subplots(figsize=(20, 20), facecolor="#0b0f19")
    ax.set_facecolor("#0b0f19")

    nodes = graph_data["nodes"]
    edges = graph_data["edges"]

    # 1. Plot Part A segments (Main arterial cruise paths)
    arterial_lines = []
    connector_lines = []
    pocket_lines = []

    for e in edges:
        coords = e["coords"]
        if e.get("highway") == "connector":
            connector_lines.append(coords)
        else:
            arterial_lines.append(coords)
            # Take last 2-3 points for approach Part B highlight
            if len(coords) >= 2:
                pocket_lines.append([coords[-2], coords[-1]])

    # Draw connectors (dashed muted teal)
    if connector_lines:
        lc_conn = LineCollection(
            connector_lines,
            colors="#14b8a6",
            linewidths=0.75,
            linestyles="dashed",
            alpha=0.55,
            zorder=2,
            label="Łączniki osiedlowe (Connectors)",
        )
        ax.add_collection(lc_conn)

    # Draw arterials (solid dark cyan / blue)
    if arterial_lines:
        lc_art = LineCollection(
            arterial_lines,
            colors="#38bdf8",
            linewidths=1.2,
            alpha=0.75,
            zorder=3,
            label="Krawędzie główne (Part A)",
        )
        ax.add_collection(lc_art)

    # Draw approach pockets (golden highlight near intersection)
    if pocket_lines:
        lc_pockets = LineCollection(
            pocket_lines,
            colors="#fbbf24",
            linewidths=2.2,
            alpha=0.9,
            zorder=4,
            label="Wloty / Kieszenie skrętowe (Part B)",
        )
        ax.add_collection(lc_pockets)

    # 2. Plot Nodes by category
    signals_x, signals_y = [], []
    priority_x, priority_y = [], []
    merge_x, merge_y = [], []
    centroids_x, centroids_y = [], []
    entries_x, entries_y = [], []

    for n in nodes:
        lon, lat = n["coords"][0], n["coords"][1]
        ntype = n["type"]

        if ntype == "centroid":
            centroids_x.append(lon)
            centroids_y.append(lat)
        elif ntype == "external_entry":
            entries_x.append(lon)
            entries_y.append(lat)
        elif ntype == "signalized_intersection":
            signals_x.append(lon)
            signals_y.append(lat)
        elif ntype == "merge_diverge":
            merge_x.append(lon)
            merge_y.append(lat)
        elif ntype == "priority_intersection":
            priority_x.append(lon)
            priority_y.append(lat)

    # Scatter points
    if priority_x:
        ax.scatter(priority_x, priority_y, c="#38bdf8", s=14, alpha=0.75, zorder=5, label="Skrzyżowania ustąp pierwszeństwa (miejskie)")
    if merge_x:
        ax.scatter(merge_x, merge_y, c="#f59e0b", marker="D", edgecolors="#ffffff", linewidths=0.6, s=24, zorder=6, label="Węzły autostradowe / łącznice (merge/diverge)")
    if signals_x:
        ax.scatter(signals_x, signals_y, c="#ef4444", edgecolors="#ffffff", linewidths=0.6, s=32, zorder=7, label="Skrzyżowania z sygnalizacją świetlną")
    if centroids_x:
        ax.scatter(centroids_x, centroids_y, c="#22c55e", marker="D", s=18, alpha=0.8, zorder=8, label="Centroidy kwartałów osiedlowych (C)")
    if entries_x:
        ax.scatter(entries_x, entries_y, c="#c084fc", marker="s", edgecolors="#ffffff", linewidths=0.8, s=48, zorder=9, label="Wjazdy zewnętrzne aglomeracji (E)")

    # Title & Legend
    meta = graph_data.get("metadata", {})
    title_text = (
        f"WROCŁAW — GRAF SYMULACYJNY DLA SILNIKA MEZOSKOPOWEGO (C++)\n"
        f"Węzły: {meta.get('total_nodes', 0):,} (Sygnalizowane: {meta.get('signalized_intersections', 0):,}, "
        f"Ustąp pierwszeństwa: {meta.get('priority_intersections', 0):,}, "
        f"Węzły autostradowe: {meta.get('motorway_junctions_merge_diverge', 0):,}, "
        f"Centroidy: {meta.get('total_centroids', 0):,}, Wjazdy: {meta.get('total_external_entries', 0):,}) | "
        f"Krawędzie: {meta.get('total_edges', 0):,} (Z wlotami Część B: 50 m)"
    )
    ax.set_title(title_text, color="#f1f5f9", fontsize=13, pad=18, fontweight="bold")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, color="#1e293b", linestyle=":", linewidth=0.5, alpha=0.6)
    ax.tick_params(colors="#94a3b8", labelsize=8)

    legend = ax.legend(
        loc="lower left",
        facecolor="#0f172a",
        edgecolor="#334155",
        labelcolor="#f8fafc",
        fontsize=9,
        framealpha=0.9,
    )
    legend.get_frame().set_linewidth(1.0)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(output_path, dpi=200, facecolor=fig.get_facecolor())
    plt.close()
    print(f"[+] Preview successfully saved: {output_path} ({output_path.stat().st_size / (1024 * 1024):.2f} MB)")


def main():
    parser = argparse.ArgumentParser(
        description="Builds simulation-ready directed graph from contracted topological network."
    )
    parser.add_argument(
        "--input", "-i",
        type=Path,
        default=DEFAULT_INPUT,
        help=f"Input contracted network JSON (default: {DEFAULT_INPUT})",
    )
    parser.add_argument(
        "--output", "-o",
        type=Path,
        default=DEFAULT_OUTPUT,
        help=f"Output simulation network JSON (default: {DEFAULT_OUTPUT})",
    )
    parser.add_argument(
        "--preview", "-p",
        type=Path,
        default=DEFAULT_PREVIEW,
        help=f"Output visual preview PNG path (default: {DEFAULT_PREVIEW})",
    )
    parser.add_argument(
        "--cluster-radius",
        type=float,
        default=35.0,
        help="Intersection clustering radius in meters (default: 35.0m)",
    )
    parser.add_argument(
        "--pocket-length",
        type=float,
        default=50.0,
        help="Default approach pocket (Part B) length in meters (default: 50.0m)",
    )
    parser.add_argument(
        "--signal-snap-radius",
        type=float,
        default=45.0,
        help="Max distance along approach edge to snap OSM traffic_signals to junction (default: 45.0m)",
    )
    parser.add_argument(
        "--plot-preview",
        action="store_true",
        help="Generate high-resolution visualization preview PNG.",
    )

    args = parser.parse_args()

    if not args.input.exists():
        print(f"[!] Error: Input file not found: {args.input}")
        print("    Please run contract_network.py first to generate the contracted network.")
        sys.exit(1)

    print(f"[*] Reading contracted network from: {args.input}...")
    with open(args.input, "r", encoding="utf-8") as f:
        contracted_data = json.load(f)

    sim_graph = build_simulation_graph(
        contracted_data=contracted_data,
        cluster_radius_m=args.cluster_radius,
        pocket_default_length_m=args.pocket_length,
        signal_snap_radius_m=args.signal_snap_radius,
    )

    print(f"[*] Saving simulation network graph -> {args.output}...")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(sim_graph, f, indent=2)
    print(f"[+] Simulation graph saved ({args.output.stat().st_size / (1024 * 1024):.2f} MB)")

    if args.plot_preview:
        plot_simulation_graph_preview(sim_graph, args.preview)

    print("\n[OK] Simulation network generation finished successfully.")


if __name__ == "__main__":
    main()
