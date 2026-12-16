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
import heapq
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


def _try_merge_groups(
    a,
    b,
    find_fn,
    parent: dict,
    members: dict,
    centroids: dict,
    nodes_coords: dict,
    max_diameter_m: float,
    max_centroid_dist_m: float = None,
) -> bool:
    """Attempts to merge the clusters of nodes a and b if diameter and centroid bounds hold."""
    ra = find_fn(a)
    rb = find_fn(b)
    if ra == rb:
        return False

    if max_centroid_dist_m is not None:
        ca = centroids[ra]
        cb = centroids[rb]
        if haversine_distance(ca[0], ca[1], cb[0], cb[1]) > max_centroid_dist_m:
            return False

    ma = members[ra]
    mb = members[rb]
    for na in ma:
        la, lta = nodes_coords[na]
        for nb in mb:
            lb, ltb = nodes_coords[nb]
            if haversine_distance(la, lta, lb, ltb) > max_diameter_m:
                return False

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
    return True


def extract_graph_junction_merge_edges(
    skeleton_ways: list,
    junction_candidate_nids: set,
    nodes_coords: dict,
    node_layers: dict,
    traffic_signal_nids: set,
    arterial_junction_nids: set = None,
    gateway_nids: set = None,
    layer_change_nids: set = None,
) -> list:
    """
    Identifies internal junction edges between candidate intersection nodes by traversing
    the skeleton graph across degree-2 pass-through nodes.
    An edge (u, v) is marked for merging if it represents an internal component of a single
    logical intersection (same layer, or short ground-level bridge-abutment edge <= 35m):
    1. Roundabout / circular junction link (<= 90m),
    2. Short link forming a micro-cycle (<= 4 edges, perimeter <= 220m, edge <= 60m)
       such as divided-carriageway islands or slip-lane triangles,
    3. Divided-carriageway median crossing (<= 50m) between two one-way carriageways
       sharing the same street name, or a short *_link segment (<= 55m),
    4. Very short signalized sibling link (<= 30m one-way or <= 25m two-way),
    5. Straight-road centroid gateway within <= 55m of a real arterial junction,
    6. Flared Y-fork (two legs <= 55m meeting opposite one-way carriageways of the
       same street within <= 65m of each other).
    Returns a list of (length_m, u, v, has_signal) tuples.
    """
    if not skeleton_ways or not junction_candidate_nids:
        return []

    seg_adj = defaultdict(list)
    oneway_street_names = defaultdict(set)

    for w in skeleton_ways:
        nids = w.get("node_ids", [])
        if len(nids) < 2:
            continue
        hw = w.get("highway", "")
        name = w.get("name")
        is_oneway, _ = _parse_oneway_flags(w)
        is_roundabout = w.get("junction") in ("roundabout", "circular")
        has_link = str(hw).endswith("_link")
        layer = w.get("layer", 1 if w.get("is_bridge", False) else 0)
        wid = w.get("id")

        for i in range(len(nids) - 1):
            a, b = nids[i], nids[i + 1]
            if a not in nodes_coords or b not in nodes_coords:
                continue
            seg_len = haversine_distance(
                nodes_coords[a][0], nodes_coords[a][1],
                nodes_coords[b][0], nodes_coords[b][1],
            )
            seg_info = {
                "len": seg_len,
                "name": name,
                "has_link": has_link,
                "is_oneway": is_oneway,
                "is_roundabout": is_roundabout,
                "layer": layer,
                "way_id": wid,
                "seg_idx": i,
            }
            seg_adj[a].append((b, seg_info))
            seg_adj[b].append((a, seg_info))

            if is_oneway and name:
                if a in junction_candidate_nids:
                    oneway_street_names[a].add(name)
                if b in junction_candidate_nids:
                    oneway_street_names[b].add(name)

    visited_segs = set()
    j_edges = []
    j_adj = defaultdict(list)
    edge_counter = 0

    for u in junction_candidate_nids:
        for first_nbr, first_info in seg_adj.get(u, []):
            seg_key = (
                min((type(u).__name__, str(u)), (type(first_nbr).__name__, str(first_nbr))),
                max((type(u).__name__, str(u)), (type(first_nbr).__name__, str(first_nbr))),
                first_info["way_id"],
                first_info["seg_idx"],
            )
            if seg_key in visited_segs:
                continue
            visited_segs.add(seg_key)

            total_len = first_info["len"]
            names = {first_info["name"]} if first_info["name"] else set()
            has_link = first_info["has_link"]
            is_roundabout = first_info["is_roundabout"]
            all_oneway = first_info["is_oneway"]
            min_layer = first_info["layer"]
            has_signal = (u in traffic_signal_nids) or (first_nbr in traffic_signal_nids)

            prev = u
            curr = first_nbr
            path_seen = {u, curr}

            while curr not in junction_candidate_nids:
                nbrs = seg_adj.get(curr, [])
                if len(nbrs) != 2:
                    break
                next_pair = None
                for cand_nbr, cand_info in nbrs:
                    if cand_nbr != prev:
                        next_pair = (cand_nbr, cand_info)
                        break
                if next_pair is None:
                    break
                nxt, nxt_info = next_pair
                nxt_key = (
                    min((type(curr).__name__, str(curr)), (type(nxt).__name__, str(nxt))),
                    max((type(curr).__name__, str(curr)), (type(nxt).__name__, str(nxt))),
                    nxt_info["way_id"],
                    nxt_info["seg_idx"],
                )
                if nxt_key in visited_segs or nxt in path_seen:
                    break
                visited_segs.add(nxt_key)
                path_seen.add(nxt)

                total_len += nxt_info["len"]
                if nxt_info["name"]:
                    names.add(nxt_info["name"])
                has_link = has_link or nxt_info["has_link"]
                is_roundabout = is_roundabout or nxt_info["is_roundabout"]
                all_oneway = all_oneway and nxt_info["is_oneway"]
                min_layer = min(min_layer, nxt_info["layer"])
                if nxt in traffic_signal_nids:
                    has_signal = True

                prev = curr
                curr = nxt

            v = curr
            if v in junction_candidate_nids and u != v:
                edge_counter += 1
                edge_obj = {
                    "id": edge_counter,
                    "u": u,
                    "v": v,
                    "length_m": total_len,
                    "names": names,
                    "has_link": has_link,
                    "is_roundabout": is_roundabout,
                    "all_oneway": all_oneway,
                    "min_layer": min_layer,
                    "has_signal": has_signal,
                }
                j_edges.append(edge_obj)
                is_ow_or_link = all_oneway or has_link
                j_adj[u].append((v, edge_counter, total_len, is_ow_or_link))
                j_adj[v].append((u, edge_counter, total_len, is_ow_or_link))

    def _in_short_cycle(edge_obj: dict, max_edges: int = 4, max_perim_m: float = 220.0) -> bool:
        e_id = edge_obj["id"]
        u_start = edge_obj["u"]
        v_target = edge_obj["v"]
        e_len = edge_obj["length_m"]
        e_ow_link = edge_obj["all_oneway"] or edge_obj["has_link"]
        budget = max_perim_m - e_len
        if budget <= 0.0:
            return False

        best = {(u_start, 0, e_ow_link): 0.0}
        heap = [(0.0, 0, e_ow_link, u_start)]
        while heap:
            cur_d, hops, has_ow, cur = heapq.heappop(heap)
            if cur_d > best.get((cur, hops, has_ow), float("inf")):
                continue
            if hops >= max_edges - 1:
                continue
            for nbr, nbr_eid, step_len, nbr_ow_link in j_adj[cur]:
                if nbr_eid == e_id:
                    continue
                nd = cur_d + step_len
                if nd > budget:
                    continue
                nhas_ow = has_ow or nbr_ow_link
                if nbr == v_target:
                    total_perim = nd + e_len
                    if total_perim <= 180.0 or (nhas_ow and total_perim <= max_perim_m):
                        return True
                    continue
                nhops = hops + 1
                state = (nbr, nhops, nhas_ow)
                if nd < best.get(state, float("inf")):
                    best[state] = nd
                    heapq.heappush(heap, (nd, nhops, nhas_ow, nbr))
        return False

    merge_edges = []
    added_pairs = set()
    best_gw_target = {}

    def _add_merge(length_m: float, u_nid, v_nid, has_sig: bool):
        key = (
            min((type(u_nid).__name__, str(u_nid)), (type(v_nid).__name__, str(v_nid))),
            max((type(u_nid).__name__, str(u_nid)), (type(v_nid).__name__, str(v_nid))),
        )
        if key not in added_pairs:
            added_pairs.add(key)
            merge_edges.append((length_m, u_nid, v_nid, has_sig))

    for e in j_edges:
        u, v = e["u"], e["v"]
        lu, lv = node_layers.get(u, 0), node_layers.get(v, 0)
        same_layer = (lu == lv)
        abutment_bridge = (
            (not same_layer)
            and bool(layer_change_nids)
            and (u in layer_change_nids or v in layer_change_nids)
            and e["min_layer"] == min(lu, lv)
            and e["length_m"] <= 35.0
        )
        if not same_layer and not abutment_bridge:
            continue

        length_m = e["length_m"]
        should_merge = False

        # Rule 1: Roundabout / circular segments merge regardless of outer roundabout diameter
        if e["is_roundabout"] and length_m <= 150.0:
            should_merge = True
        # Rule 2: Short *_link ramp / slip-lane segments
        elif e["has_link"] and length_m <= 50.0:
            should_merge = True
        # Rule 3: Divided-carriageway median crossing between opposing same-name one-way streets
        elif length_m <= 50.0:
            shared_ow = oneway_street_names[u] & oneway_street_names[v]
            if shared_ow and (not e["names"] or not (e["names"] & shared_ow)):
                should_merge = True

        # Rule 4: Short micro-cycle (island / split carriageway)
        if not should_merge and same_layer and length_m <= 60.0 and _in_short_cycle(e):
            should_merge = True

        # Rule 5: Short signalized sibling link (or ground-level abutment pair)
        if not should_merge and e["has_signal"]:
            if (e["all_oneway"] and length_m <= 30.0) or length_m <= 25.0:
                should_merge = True

        # Rule 8: Staggered opposite-side residential gateways sharing a traffic signal
        if not should_merge and same_layer and e["has_signal"] and length_m <= 45.0 and arterial_junction_nids and gateway_nids:
            u_is_gw = (u in gateway_nids) and (u not in arterial_junction_nids)
            v_is_gw = (v in gateway_nids) and (v not in arterial_junction_nids)
            if u_is_gw and v_is_gw:
                should_merge = True

        # Rule 6: Straight-road centroid gateway attaches ONLY to its single closest arterial junction (no chaining!)
        if not should_merge and same_layer and length_m <= 55.0 and arterial_junction_nids and gateway_nids:
            u_is_gw = (u in gateway_nids) and (u not in arterial_junction_nids)
            v_is_gw = (v in gateway_nids) and (v not in arterial_junction_nids)
            if u_is_gw and v in arterial_junction_nids:
                prev_best = best_gw_target.get(u)
                if prev_best is None or length_m < prev_best[0]:
                    best_gw_target[u] = (length_m, u, v, e["has_signal"])
            elif v_is_gw and u in arterial_junction_nids:
                prev_best = best_gw_target.get(v)
                if prev_best is None or length_m < prev_best[0]:
                    best_gw_target[v] = (length_m, v, u, e["has_signal"])

        if should_merge:
            _add_merge(length_m, u, v, e["has_signal"])

    for length_m, gw_nid, art_nid, has_sig in best_gw_target.values():
        _add_merge(length_m, gw_nid, art_nid, has_sig)

    # Rule 7: Flared Y-fork connecting two same-street one-way carriageways within <= 65m
    edge_sig_lookup = {e["id"]: e["has_signal"] for e in j_edges}
    for w, nbrs in j_adj.items():
        lw = node_layers.get(w, 0)
        short_nbrs = [
            (nbr, eid, d)
            for nbr, eid, d, _ in nbrs
            if d <= 55.0 and node_layers.get(nbr, 0) == lw and oneway_street_names.get(nbr)
        ]
        if len(short_nbrs) < 2:
            continue
        for i in range(len(short_nbrs)):
            a, eid_a, len_a = short_nbrs[i]
            ca = nodes_coords.get(a)
            if not ca:
                continue
            for j in range(i + 1, len(short_nbrs)):
                b, eid_b, len_b = short_nbrs[j]
                if a == b or not (oneway_street_names[a] & oneway_street_names[b]):
                    continue
                cb = nodes_coords.get(b)
                if cb and haversine_distance(ca[0], ca[1], cb[0], cb[1]) <= 65.0:
                    _add_merge(len_a, w, a, edge_sig_lookup.get(eid_a, False))
                    _add_merge(len_b, w, b, edge_sig_lookup.get(eid_b, False))

    return merge_edges


def cluster_intersection_nodes(
    candidate_node_ids: set,
    nodes_coords: dict,
    node_layers: dict,
    traffic_signal_nids: set,
    cluster_radius_m: float = 20.0,
    max_cluster_diameter_m: float = None,
    graph_merge_edges: list = None,
    max_graph_diameter_m: float = None,
):
    """
    Clusters candidate intersection nodes into logical junctions using:
    1. Graph-based topological merging along internal intersection edges (if provided),
       bounded by max_graph_diameter_m (default max(95.0, 2.5 * cluster_radius_m)),
    2. Bounded-diameter agglomerative spatial merging for remaining nearby nodes:
       - Nodes are grouped if centroid distance <= cluster_radius_m,
       - Resulting cluster diameter <= max_cluster_diameter_m (default 1.8 * cluster_radius_m),
       - AND they share the EXACT same elevation layer.
    """
    if max_cluster_diameter_m is None:
        max_cluster_diameter_m = max(cluster_radius_m, 1.8 * cluster_radius_m)
    if max_graph_diameter_m is None:
        max_graph_diameter_m = max(250.0, 5.0 * cluster_radius_m)

    cell_size_deg = max(0.0001, cluster_radius_m / 111000.0)
    grid = defaultdict(list)

    valid_nids = []
    valid_set = set()
    for nid in candidate_node_ids:
        if nid not in nodes_coords:
            continue
        valid_nids.append(nid)
        valid_set.add(nid)
        lon, lat = nodes_coords[nid]
        layer = node_layers.get(nid, 0)
        gx = int(lon / cell_size_deg)
        gy = int(lat / cell_size_deg)
        grid[(layer, gx, gy)].append(nid)

    parent = {nid: nid for nid in valid_nids}
    members = {nid: [nid] for nid in valid_nids}
    centroids = {nid: nodes_coords[nid] for nid in valid_nids}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    # Phase 1: Graph-based merging along topological internal intersection edges
    signalized_edges_merged = []
    if graph_merge_edges:
        for length_m, u, v, has_sig in sorted(graph_merge_edges, key=lambda item: item[0]):
            if u not in valid_set or v not in valid_set:
                continue
            merged = _try_merge_groups(
                u, v, find, parent, members, centroids, nodes_coords,
                max_diameter_m=max_graph_diameter_m,
                max_centroid_dist_m=None,
            )
            if (merged or find(u) == find(v)) and has_sig:
                signalized_edges_merged.append(u)

    # Phase 2: Spatial grid fallback for remaining close nodes on the same layer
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

    for _, a, b in pairs:
        _try_merge_groups(
            a, b, find, parent, members, centroids, nodes_coords,
            max_diameter_m=max_cluster_diameter_m,
            max_centroid_dist_m=cluster_radius_m,
        )

    signal_roots_from_edges = {find(u) for u in signalized_edges_merged}

    clusters = []
    for root in valid_nids:
        if parent[root] != root:
            continue
        group = members[root]
        avg_lon, avg_lat = centroids[root]
        layer_a = min(node_layers.get(n, 0) for n in group)
        has_signals = (root in signal_roots_from_edges) or any(
            n in traffic_signal_nids for n in group
        )
        clusters.append({
            "member_node_ids": group,
            "layer": layer_a,
            "lon": avg_lon,
            "lat": avg_lat,
            "has_traffic_lights": has_signals,
        })

    return clusters


def _merge_contracted_edge_signals(
    e_in: dict,
    e_out: dict,
    mid_node: dict,
    new_edge_id: str,
    edge_signals: dict,
    is_twoway: bool,
):
    """Combines edge_signals entries when contracting e_in -> mid_node -> e_out."""
    if edge_signals is None:
        return
    merged = []
    len_in = e_in["total_length_m"]
    len_out = e_out["total_length_m"]

    for sig in edge_signals.get(e_out["id"], []):
        merged.append({
            **sig,
            "dist_from_start_m": sig["dist_from_start_m"] + len_in,
        })
    for sig in edge_signals.get(e_in["id"], []):
        merged.append({
            **sig,
            "dist_to_end_m": sig["dist_to_end_m"] + len_out,
        })
    if mid_node.get("has_traffic_lights"):
        merged.append({
            "dist_to_end_m": len_out,
            "dist_from_start_m": len_in,
            "sig_dir": None,
            "is_oneway": not is_twoway,
        })

    if merged:
        edge_signals[new_edge_id] = merged
    edge_signals.pop(e_in["id"], None)
    edge_signals.pop(e_out["id"], None)


def contract_transit_nodes(
    sim_nodes: dict,
    sim_edges: list,
    pocket_default_length_m: float = 50.0,
    edge_signals: dict = None,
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

            # Clean up collapsed self-loops on temporary TRANSIT_SPLIT_* nodes
            if nid.startswith("TRANSIT_SPLIT_"):
                inc_sources = {edges_by_id[eid]["from_node"] for eid in inc if eid in edges_by_id}
                out_targets = {edges_by_id[eid]["to_node"] for eid in out if eid in edges_by_id}
                if len(inc_sources) == 1 and inc_sources == out_targets:
                    u = next(iter(inc_sources))
                    if u != nid and u in sim_nodes:
                        has_loop_sig = bool(node.get("has_traffic_lights"))
                        if edge_signals:
                            for eid in list(inc) + list(out):
                                if edge_signals.get(eid):
                                    has_loop_sig = True
                        if has_loop_sig:
                            sim_nodes[u]["has_traffic_lights"] = True
                        inc_set = set(inc)
                        out_set = set(out)
                        sim_nodes[u]["outgoing_edge_ids"] = [
                            eid for eid in sim_nodes[u]["outgoing_edge_ids"] if eid not in inc_set
                        ]
                        sim_nodes[u]["incoming_edge_ids"] = [
                            eid for eid in sim_nodes[u]["incoming_edge_ids"] if eid not in out_set
                        ]
                        for eid in list(inc_set | out_set):
                            edges_by_id.pop(eid, None)
                            if edge_signals is not None:
                                edge_signals.pop(eid, None)
                        del sim_nodes[nid]
                        changed = True
                        total_contracted += 1
                        continue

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

                # Merge edge signal metadata onto new_edge_id
                _merge_contracted_edge_signals(
                    e_in=e_in,
                    e_out=e_out,
                    mid_node=node,
                    new_edge_id=new_edge_id,
                    edge_signals=edge_signals,
                    is_twoway=False,
                )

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

                # Merge edge signal metadata for both directions
                _merge_contracted_edge_signals(
                    e_in=e_u_nid,
                    e_out=e_nid_w,
                    mid_node=node,
                    new_edge_id=new_uw_id,
                    edge_signals=edge_signals,
                    is_twoway=True,
                )
                _merge_contracted_edge_signals(
                    e_in=e_w_nid,
                    e_out=e_nid_u,
                    mid_node=node,
                    new_edge_id=new_wu_id,
                    edge_signals=edge_signals,
                    is_twoway=True,
                )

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


def _signed_lateral_offset_m(coords: list) -> float:
    """
    Returns the maximum-magnitude signed lateral offset (in meters) of interior
    polyline points from the chord connecting coords[0] -> coords[-1].
    Positive = left of directed chord, negative = right of directed chord.
    """
    if len(coords) < 3:
        return 0.0
    x0, y0 = coords[0][0], coords[0][1]
    x1, y1 = coords[-1][0], coords[-1][1]
    lat_rad = math.radians(0.5 * (y0 + y1))
    cos_lat = math.cos(lat_rad)
    m_per_deg_lat = 111320.0
    m_per_deg_lon = 111320.0 * cos_lat

    dx = (x1 - x0) * m_per_deg_lon
    dy = (y1 - y0) * m_per_deg_lat
    chord_len = math.hypot(dx, dy)
    if chord_len < 1e-6:
        return 0.0

    best_offset = 0.0
    for pt in coords[1:-1]:
        px = (pt[0] - x0) * m_per_deg_lon
        py = (pt[1] - y0) * m_per_deg_lat
        signed_dist = (dx * py - dy * px) / chord_len
        if abs(signed_dist) > abs(best_offset):
            best_offset = signed_dist
    return best_offset


def _turn_semantic_rank(lane_turns: list) -> float:
    """Returns average left-to-right rank (-1=left, 0=through, +1=right) for tie-breaking."""
    if not lane_turns:
        return 0.0
    total = 0.0
    for t in lane_turns:
        s = str(t).lower()
        if "left" in s or "reverse" in s:
            total -= 1.0
        elif "right" in s:
            total += 1.0
    return total / len(lane_turns)


def merge_parallel_road_edges(
    sim_nodes: dict,
    sim_edges: list,
    edge_signals: dict = None,
) -> tuple[list, int]:
    """
    Merges parallel directed road edges sharing the exact same (from_node, to_node) pair
    (e.g., a main carriageway and a separate right-turn slip lane from X into junction V).
    Preserves the main edge's geometry/attributes while summing Part B lanes and
    concatenating lane_turns in left-to-right order.
    """
    grouped: dict[tuple[str, str], list] = {}
    connectors = []

    for e in sim_edges:
        if e.get("highway") == "connector":
            connectors.append(e)
            continue
        key = (e["from_node"], e["to_node"])
        grouped.setdefault(key, []).append(e)

    def _primary_score(e: dict) -> tuple:
        hw = str(e.get("highway") or "")
        is_not_link = 0 if hw.endswith("_link") else 1
        turns = e["part_b"].get("lane_turns") or []
        has_through = 1 if any("through" in str(t) for t in turns) else 0
        return (
            is_not_link,
            has_through,
            e["part_b"]["lanes_count"],
            e["part_a"]["lanes_count"],
            e.get("speed_limit_kmh", 0),
            -e.get("total_length_m", 0.0),
        )

    merged_edges = list(connectors)
    removed_ids = set()
    total_merged_count = 0

    for (u, v), group in grouped.items():
        if len(group) == 1:
            merged_edges.append(group[0])
            continue

        primary = max(group, key=_primary_score)

        # Order edges left-to-right relative to u -> v
        ordered = sorted(
            group,
            key=lambda e: (
                -round(_signed_lateral_offset_m(e["coords"]), 3),
                _turn_semantic_rank(e["part_b"].get("lane_turns") or []),
                e["id"],
            ),
        )

        merged_lanes_b = 0
        merged_turns = []
        for e in ordered:
            lb = max(1, int(e["part_b"]["lanes_count"]))
            turns = list(e["part_b"].get("lane_turns") or [])
            if len(turns) != lb:
                turns = generate_default_lane_turns(lb)
            merged_lanes_b += lb
            merged_turns.extend(turns)

        primary["part_b"]["lanes_count"] = merged_lanes_b
        primary["part_b"]["lane_turns"] = merged_turns

        for e in group:
            if e["id"] == primary["id"]:
                continue
            removed_ids.add(e["id"])
            total_merged_count += 1
            if edge_signals is not None:
                other_sigs = edge_signals.pop(e["id"], None)
                if other_sigs and primary["id"] not in edge_signals:
                    edge_signals[primary["id"]] = other_sigs

        merged_edges.append(primary)

    if removed_ids:
        for node in sim_nodes.values():
            node["incoming_edge_ids"] = [eid for eid in node["incoming_edge_ids"] if eid not in removed_ids]
            node["outgoing_edge_ids"] = [eid for eid in node["outgoing_edge_ids"] if eid not in removed_ids]

    print(f"[+] Parallel edge merging: consolidated {total_merged_count:,} parallel slip/branch edges into main approaches.")
    return merged_edges, total_merged_count


def relax_simplified_junction_lane_turns(
    sim_nodes: dict,
    sim_edges: list,
    simplified_junction_cids: set,
) -> int:
    """
    Relaxes degenerate uniform one-sided `part_b.lane_turns` (e.g. ['right', 'right', 'right']
    or ['left', 'left']) on multi-lane approaches entering simplified/collapsed roundabouts or
    multi-node clustered junctions that feed >= 2 distinct outgoing road arms.
    Preserves legitimate single-exit slip lanes and multi-turn exclusions (e.g. ['left', 'right']).
    """
    edges_by_id = {e["id"]: e for e in sim_edges}
    relaxed_count = 0
    one_sided_turns = {"left", "slight_left", "right", "slight_right"}

    for e in sim_edges:
        if e.get("highway") == "connector":
            continue
        v_id = e["to_node"]
        if v_id not in simplified_junction_cids:
            continue

        part_b = e.get("part_b", {})
        lt = part_b.get("lane_turns") or []
        if len(lt) < 2:
            continue
        unique_turns = {str(t).strip() for t in lt}
        if len(unique_turns) != 1:
            continue
        only_turn = next(iter(unique_turns))
        if only_turn not in one_sided_turns:
            continue

        v_node = sim_nodes.get(v_id)
        if not v_node:
            continue
        non_backtrack_outs = [
            oeid
            for oeid in v_node.get("outgoing_edge_ids", [])
            if oeid in edges_by_id
            and edges_by_id[oeid].get("highway") != "connector"
            and edges_by_id[oeid].get("to_node") != e["from_node"]
        ]
        if len(non_backtrack_outs) < 2:
            continue

        part_b["lane_turns"] = ["none"] * len(lt)
        relaxed_count += 1

    if relaxed_count > 0:
        print(
            f"[+] Relaxed degenerate uniform lane_turns to 'none' on {relaxed_count:,} "
            f"multi-lane approaches into simplified junctions/roundabouts."
        )
    return relaxed_count


def assign_traffic_lights_from_approaches(
    sim_nodes: dict,
    sim_edges: list,
    edge_signals: dict,
    signal_snap_radius_m: float = 45.0,
) -> int:
    """
    Stage 2: Assigns has_traffic_lights on consolidated intersection vertices in the
    finalized (vertex = intersection, edge = road) graph.
    For every consolidated intersection node V:
    - Keeps True if V already absorbed a signal node/internal edge during Stage 1,
    - Otherwise inspects every incoming road approach edge (walking past any remaining
      uncontracted TRANSIT_SPLIT_* nodes) up to signal_snap_radius_m before V.
    If any approach carries a matching stop-line signal, V gets has_traffic_lights = True.
    """
    if signal_snap_radius_m <= 0.0:
        return sum(1 for n in sim_nodes.values() if n.get("has_traffic_lights"))

    edges_by_id = {e["id"]: e for e in sim_edges}

    def _upstream_dist_past_splits(start_node_id: str, initial_dist: float, visited: set) -> float:
        cur_id = start_node_id
        acc = initial_dist
        seen = set(visited)
        while cur_id.startswith("TRANSIT_SPLIT_") and cur_id in sim_nodes and cur_id not in seen:
            seen.add(cur_id)
            inc_road = [
                edges_by_id[eid]
                for eid in sim_nodes[cur_id]["incoming_edge_ids"]
                if eid in edges_by_id and edges_by_id[eid].get("highway") != "connector"
            ]
            if not inc_road:
                break
            prev_e = inc_road[0]
            acc += prev_e["total_length_m"]
            cur_id = prev_e["from_node"]
        return acc

    for nid, node in sim_nodes.items():
        if nid.startswith("TRANSIT_SPLIT_") or node["type"] in ("external_entry", "centroid"):
            continue
        if node.get("has_traffic_lights"):
            continue

        found_signal = False
        for eid in node["incoming_edge_ids"]:
            if eid not in edges_by_id:
                continue
            cur_e = edges_by_id[eid]
            if cur_e.get("highway") == "connector":
                continue

            offset_to_v = 0.0
            seen_splits = {nid}

            while cur_e is not None and offset_to_v <= signal_snap_radius_m:
                for sig in edge_signals.get(cur_e["id"], []):
                    d_to_v = sig["dist_to_end_m"] + offset_to_v
                    if d_to_v > signal_snap_radius_m:
                        continue
                    if sig["is_oneway"]:
                        found_signal = True
                        break
                    sig_dir = sig.get("sig_dir")
                    if sig_dir == "forward":
                        found_signal = True
                        break
                    if sig_dir == "backward":
                        continue
                    d_from_u = _upstream_dist_past_splits(
                        cur_e["from_node"], sig["dist_from_start_m"], seen_splits
                    )
                    if d_to_v <= d_from_u + 1e-6:
                        found_signal = True
                        break

                if found_signal:
                    break

                prev_nid = cur_e["from_node"]
                if not prev_nid.startswith("TRANSIT_SPLIT_") or prev_nid in seen_splits or prev_nid not in sim_nodes:
                    break

                seen_splits.add(prev_nid)
                offset_to_v += cur_e["total_length_m"]
                if offset_to_v > signal_snap_radius_m:
                    break

                split_node = sim_nodes[prev_nid]
                if split_node.get("has_traffic_lights"):
                    d_from_u = _upstream_dist_past_splits(prev_nid, 0.0, seen_splits - {prev_nid})
                    inc_splits = [
                        edges_by_id[seid]
                        for seid in split_node["incoming_edge_ids"]
                        if seid in edges_by_id and edges_by_id[seid].get("highway") != "connector"
                    ]
                    out_splits = [
                        edges_by_id[seid]
                        for seid in split_node["outgoing_edge_ids"]
                        if seid in edges_by_id and edges_by_id[seid].get("highway") != "connector"
                    ]
                    is_oneway_split = (len(out_splits) == 1 and len(inc_splits) <= 1)
                    if is_oneway_split or offset_to_v <= d_from_u + 1e-6 or not inc_splits:
                        found_signal = True
                        break

                next_inc = [
                    edges_by_id[seid]
                    for seid in split_node["incoming_edge_ids"]
                    if seid in edges_by_id
                    and edges_by_id[seid].get("highway") != "connector"
                    and edges_by_id[seid]["from_node"] not in seen_splits
                ]
                if len(next_inc) != 1:
                    break
                cur_e = next_inc[0]

            if found_signal:
                node["has_traffic_lights"] = True
                break

    return sum(
        1 for nid, n in sim_nodes.items()
        if not nid.startswith("TRANSIT_SPLIT_")
        and n["type"] not in ("external_entry", "centroid")
        and n.get("has_traffic_lights")
    )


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
        if nid.startswith("TRANSIT_SPLIT_"):
            node["has_traffic_lights"] = False
            node["type"] = "transit_node"
            continue

        incident_eids = node["incoming_edge_ids"] + node["outgoing_edge_ids"]
        incident_edges = [edges_by_id[eid] for eid in incident_eids if eid in edges_by_id]
        hw_classes = {e.get("highway") for e in incident_edges}

        # Check if connected to motorway / trunk infrastructure
        has_motorway = any(h in ("motorway", "motorway_link", "trunk", "trunk_link") for h in hw_classes)
        distinct_neighbors = set()
        distinct_road_neighbors = set()
        for e in incident_edges:
            nbr = e["from_node"] if e["to_node"] == nid else e["to_node"]
            distinct_neighbors.add(nbr)
            if e.get("highway") != "connector":
                distinct_road_neighbors.add(nbr)

        if node.get("has_traffic_lights"):
            if len(distinct_road_neighbors) == 2:
                # Straight-road pedestrian crossing / connector-only junction, not a road intersection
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
    traffic_signal_directions: dict = None,
) -> set:
    """
    Propagates OSM approach traffic_signal nodes along the roadway graph (ignoring
    degree-2 way-split nodes) up to signal_snap_radius_m along the polyline:
    - On one-way paths, walks strictly downstream to the first reachable junction.
    - On two-way paths, respects traffic_signals:direction if provided; otherwise
      snaps to the closest reachable junction within signal_snap_radius_m.
    - If target_nids is provided, snaps only onto nodes in target_nids (true junctions).
    """
    if not traffic_signal_nids or signal_snap_radius_m <= 0.0:
        return set(traffic_signal_nids)

    allowed_targets = candidate_nids if target_nids is None else target_nids
    snapped = set(traffic_signal_nids)

    dir_adj = defaultdict(list)
    way_fwd_nbrs = defaultdict(set)
    way_bwd_nbrs = defaultdict(set)

    for w in skeleton_ways:
        nids = w.get("node_ids", [])
        if len(nids) < 2:
            continue

        is_oneway, is_reverse = _parse_oneway_flags(w)
        for i in range(len(nids) - 1):
            a, b = nids[i], nids[i + 1]
            if a in nodes_coords and b in nodes_coords:
                d = haversine_distance(
                    nodes_coords[a][0], nodes_coords[a][1],
                    nodes_coords[b][0], nodes_coords[b][1],
                )
            else:
                d = float("inf")

            if is_oneway and not is_reverse:
                dir_adj[a].append((b, d, True))
            elif is_oneway and is_reverse:
                dir_adj[b].append((a, d, True))
            else:
                dir_adj[a].append((b, d, False))
                dir_adj[b].append((a, d, False))
                way_fwd_nbrs[a].add(b)
                way_bwd_nbrs[b].add(a)

    for sn in traffic_signal_nids:
        if sn not in dir_adj:
            continue

        sig_dir = None
        if traffic_signal_directions:
            sig_dir = (
                traffic_signal_directions.get(sn)
                or traffic_signal_directions.get(str(sn))
            )
            if sig_dir:
                sig_dir = str(sig_dir).strip().lower()

        # State: (dist_m, used_twoway, node_id)
        best_dist = {sn: 0.0}
        heap = []

        for nbr, step_d, is_ow in dir_adj[sn]:
            if step_d > signal_snap_radius_m:
                continue
            if not is_ow:
                if sig_dir == "forward" and nbr not in way_fwd_nbrs.get(sn, set()):
                    continue
                if sig_dir == "backward" and nbr not in way_bwd_nbrs.get(sn, set()):
                    continue
            used_tw = not is_ow
            if step_d < best_dist.get(nbr, float("inf")):
                best_dist[nbr] = step_d
                heapq.heappush(heap, (step_d, used_tw, nbr))

        reached_oneway = []
        reached_twoway = []

        while heap:
            cur_d, used_tw, cur = heapq.heappop(heap)
            if cur_d > best_dist.get(cur, float("inf")):
                continue
            if cur != sn and cur in allowed_targets:
                if used_tw:
                    reached_twoway.append((cur_d, cur))
                else:
                    reached_oneway.append((cur_d, cur))
                continue  # Stop at the first junction along each approach

            for nbr, step_d, is_ow in dir_adj.get(cur, []):
                nd = cur_d + step_d
                if nd <= signal_snap_radius_m and nd < best_dist.get(nbr, float("inf")):
                    best_dist[nbr] = nd
                    heapq.heappush(heap, (nd, used_tw or (not is_ow), nbr))

        for _, target in reached_oneway:
            snapped.add(target)

        if reached_twoway:
            if sig_dir in ("forward", "backward"):
                for _, target in reached_twoway:
                    snapped.add(target)
            else:
                min_d = min(d for d, _ in reached_twoway)
                for d, target in reached_twoway:
                    if d <= min_d + 1e-6:
                        snapped.add(target)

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
    traffic_signal_directions = contracted_data.get("traffic_signal_directions", {})

    # Convert nodes dict keys to int if necessary
    nodes_coords = {}
    for k, v in raw_nodes.items():
        try:
            nodes_coords[int(k)] = (float(v[0]), float(v[1]))
        except Exception:
            nodes_coords[k] = (float(v[0]), float(v[1]))

    # Map node layers and identify junctions:
    node_layers = {}
    node_layers_set = defaultdict(set)
    node_way_count = defaultdict(int)
    node_highway_types = defaultdict(set)
    skeleton_adj = defaultdict(set)
    way_endpoints = set()
    roundabout_nids = set()

    for w in skeleton_ways:
        layer = w.get("layer", 1 if w.get("is_bridge", False) else 0)
        hw = w.get("highway")
        nids = w["node_ids"]
        if nids:
            way_endpoints.add(nids[0])
            way_endpoints.add(nids[-1])
        if str(w.get("junction") or "").strip().lower() == "roundabout":
            roundabout_nids.update(nids)
        for i, nid in enumerate(nids):
            node_layers[nid] = max(node_layers.get(nid, 0), layer)
            node_layers_set[nid].add(layer)
            node_way_count[nid] += 1
            if hw:
                node_highway_types[nid].add(hw)
            if i + 1 < len(nids):
                skeleton_adj[nid].add(nids[i + 1])
                skeleton_adj[nids[i + 1]].add(nid)

    layer_change_nids = {nid for nid, ls in node_layers_set.items() if len(ls) > 1}

    ext_entry_nids = set()
    for e in ext_entries:
        if "node_ids" in e:
            ext_entry_nids.update(e["node_ids"])
        elif "node_id" in e:
            ext_entry_nids.add(e["node_id"])

    valid_gateway_nids = set()
    for c in connectors:
        gw_nid = c.get("to") or c.get("gateway_node_id")
        if gw_nid is None or gw_nid in ext_entry_nids:
            continue
        hw_types = node_highway_types.get(gw_nid, set())
        if hw_types and all(h in ("motorway", "motorway_link") for h in hw_types):
            continue
        valid_gateway_nids.add(gw_nid)

    arterial_junction_nids = {nid for nid, nbrs in skeleton_adj.items() if len(nbrs) >= 3}

    # True junctions include branching skeleton nodes, centroid gateways, and external entries
    true_junction_nids = (
        arterial_junction_nids
        | valid_gateway_nids
        | ext_entry_nids
    )

    # Real junction candidates (excluding pure degree-2 OSM way-split nodes)
    junction_candidate_nids = (
        {nid for nid, nbrs in skeleton_adj.items() if len(nbrs) != 2}
        | valid_gateway_nids
        | ext_entry_nids
        | layer_change_nids
    )

    # All split points needed to slice skeleton_ways into directed edges
    candidate_nids = set(way_endpoints) | junction_candidate_nids
    for nid, count in node_way_count.items():
        if count >= 2:
            candidate_nids.add(nid)

    transit_split_nids = candidate_nids - junction_candidate_nids

    # Stage 1: Consolidate raw OSM junctions into logical intersection vertices
    # (signal positions along approach edges are preserved for Stage 2)
    graph_merge_edges = extract_graph_junction_merge_edges(
        skeleton_ways=skeleton_ways,
        junction_candidate_nids=junction_candidate_nids,
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids=traffic_signal_set,
        arterial_junction_nids=arterial_junction_nids,
        gateway_nids=valid_gateway_nids,
        layer_change_nids=layer_change_nids,
    )
    print(
        f"[*] Stage 1: Clustering {len(junction_candidate_nids):,} junction candidates "
        f"(graph merge edges={len(graph_merge_edges):,}, radius={cluster_radius_m}m)..."
    )
    clusters = cluster_intersection_nodes(
        candidate_node_ids=junction_candidate_nids,
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids=traffic_signal_set,
        cluster_radius_m=cluster_radius_m,
        graph_merge_edges=graph_merge_edges,
    )
    print(f"[+] Formed {len(clusters):,} consolidated intersection junctions.")

    # Create node mapping: raw node_id -> intersection node_id
    node_to_cluster_id = {}
    sim_nodes = {}
    simplified_junction_cids = set()

    for idx, cl in enumerate(clusters):
        cid = f"INT_{idx + 1}"
        for nid in cl["member_node_ids"]:
            node_to_cluster_id[nid] = cid
        if len(cl["member_node_ids"]) > 1 or any(nid in roundabout_nids for nid in cl["member_node_ids"]):
            simplified_junction_cids.add(cid)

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

    # Add temporary singleton nodes for degree-2 way splits (contracted later by contract_transit_nodes)
    for nid in transit_split_nids:
        if nid in node_to_cluster_id or nid not in nodes_coords:
            continue
        tid = f"TRANSIT_SPLIT_{nid}"
        node_to_cluster_id[nid] = tid
        lon, lat = nodes_coords[nid]
        sim_nodes[tid] = {
            "id": tid,
            "type": "intersection",
            "has_traffic_lights": nid in traffic_signal_set,
            "layer": node_layers.get(nid, 0),
            "coords": [round(lon, 7), round(lat, 7)],
            "incoming_edge_ids": [],
            "outgoing_edge_ids": [],
            "topology_clockwise": [],
            "_incident_bearings": {},
        }

    # Add external entry nodes (E1..Em)
    ext_entry_mapping = {}
    for idx, e in enumerate(ext_entries):
        eid = e.get("short_id", f"E{idx + 1}")
        # Collect all clusters referenced by any endpoint of this external entry
        # (dual-carriageway entries wider than cluster_radius_m may split into 2 clusters in Stage 1).
        member_nids = list(
            e.get("node_ids") or ([] if e.get("node_id") is None else [e["node_id"]])
        )
        mapped_clusters = []
        for mn in member_nids:
            cl_id = node_to_cluster_id.get(mn)
            if cl_id and cl_id not in mapped_clusters:
                mapped_clusters.append(cl_id)

        if mapped_clusters:
            primary_cluster = mapped_clusters[0]
            if len(mapped_clusters) > 1:
                secondary_set = set(mapped_clusters[1:])
                for raw_nid, cl_id in list(node_to_cluster_id.items()):
                    if cl_id in secondary_set:
                        node_to_cluster_id[raw_nid] = primary_cluster
                for sec_id in mapped_clusters[1:]:
                    sec_node = sim_nodes.pop(sec_id, None)
                    if sec_node and sec_node.get("has_traffic_lights"):
                        sim_nodes[primary_cluster]["has_traffic_lights"] = True
                if e.get("lon") is not None and e.get("lat") is not None:
                    sim_nodes[primary_cluster]["coords"] = [
                        round(e["lon"], 7),
                        round(e["lat"], 7),
                    ]

            for mn in member_nids:
                node_to_cluster_id[mn] = primary_cluster

            sim_nodes[primary_cluster]["type"] = "external_entry"
            sim_nodes[primary_cluster]["map_id"] = eid
            sim_nodes[primary_cluster]["name"] = e.get("name")
            sim_nodes[primary_cluster]["ref"] = e.get("ref")
            ext_entry_mapping[eid] = primary_cluster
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
    edge_signals = {}
    edge_counter = 0

    def _get_sig_dir(nid):
        if not traffic_signal_directions:
            return None
        val = traffic_signal_directions.get(nid) or traffic_signal_directions.get(str(nid))
        return str(val).strip().lower() if val else None

    def _flip_sig_dir(sig_dir: str):
        if sig_dir == "forward":
            return "backward"
        if sig_dir == "backward":
            return "forward"
        return sig_dir

    def add_directed_edge(
        u: str,
        v: str,
        coords: list,
        speed_limit: int,
        lanes_count: int,
        turn_lanes_tag: str,
        highway_class: str,
        road_name: str,
        signals_meta: list = None,
    ):
        nonlocal edge_counter
        if u == v or len(coords) < 2:
            return

        edge_counter += 1
        edge_id = f"EDGE_{edge_counter}_{u}_{v}"
        total_len = polyline_length(coords)
        if total_len < 0.5:
            return  # skip sub-meter artifacts

        if signals_meta:
            edge_signals[edge_id] = signals_meta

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

                if u_cluster and v_cluster:
                    if u_cluster == v_cluster:
                        # Internal collapsed segment: preserve any raw signal directly on the cluster
                        if u_cluster in sim_nodes and any(sn in traffic_signal_set for sn in sub_nids):
                            sim_nodes[u_cluster]["has_traffic_lights"] = True
                    else:
                        if not is_reverse:
                            fwd_signals = []
                            for s_idx in range(1, len(sub_nids) - 1):
                                sn = sub_nids[s_idx]
                                if sn in traffic_signal_set:
                                    fwd_signals.append({
                                        "dist_from_start_m": polyline_length(sub_coords[:s_idx + 1]),
                                        "dist_to_end_m": polyline_length(sub_coords[s_idx:]),
                                        "sig_dir": _get_sig_dir(sn),
                                        "is_oneway": is_oneway,
                                    })
                            add_directed_edge(
                                u=u_cluster,
                                v=v_cluster,
                                coords=sub_coords,
                                speed_limit=speed_limit,
                                lanes_count=lanes_count,
                                turn_lanes_tag=turn_lanes_fwd,
                                highway_class=hw,
                                road_name=name,
                                signals_meta=fwd_signals,
                            )
                        if not is_oneway or is_reverse:
                            # Add reverse directed edge
                            rev_coords = list(reversed(sub_coords))
                            rev_turn_lanes = turn_lanes_bwd if not is_reverse else (turn_lanes_bwd or turn_lanes_fwd)
                            rev_signals = []
                            for s_idx in range(1, len(sub_nids) - 1):
                                sn = sub_nids[s_idx]
                                if sn in traffic_signal_set:
                                    rev_signals.append({
                                        "dist_from_start_m": polyline_length(sub_coords[s_idx:]),
                                        "dist_to_end_m": polyline_length(sub_coords[:s_idx + 1]),
                                        "sig_dir": _flip_sig_dir(_get_sig_dir(sn)),
                                        "is_oneway": is_oneway,
                                    })
                            add_directed_edge(
                                u=v_cluster,
                                v=u_cluster,
                                coords=rev_coords,
                                speed_limit=speed_limit,
                                lanes_count=lanes_count,
                                turn_lanes_tag=rev_turn_lanes,
                                highway_class=hw,
                                road_name=name,
                                signals_meta=rev_signals,
                            )

                # Reset sub-segment
                sub_nids = [nid]
                sub_coords = [coords[i]]

    # Connect residential centroids via radial connector edges
    print(f"[*] Integrating {len(connectors):,} residential centroid connectors...")
    filtered_motorway_connectors = 0
    filtered_ext_entry_connectors = 0
    aggregated_connectors = {}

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

        if not (cid_str and gw_cluster and cid_str in sim_nodes and gw_cluster in sim_nodes):
            continue

        if gw_nid in ext_entry_nids or sim_nodes[gw_cluster]["type"] == "external_entry":
            filtered_ext_entry_connectors += 1
            continue

        pair_key = (cid_str, gw_cluster)
        agg = aggregated_connectors.get(pair_key)
        if agg is None:
            agg = {
                "can_enter_block": False,
                "can_exit_block": False,
                "raw_gws": set(),
            }
            aggregated_connectors[pair_key] = agg

        agg["can_enter_block"] = agg["can_enter_block"] or bool(c.get("can_enter_block", True))
        agg["can_exit_block"] = agg["can_exit_block"] or bool(c.get("can_exit_block", True))
        agg["raw_gws"].add(gw_nid)

    deduped_connector_merges = 0
    for (cid_str, gw_cluster), agg in aggregated_connectors.items():
        c_coords = sim_nodes[cid_str]["coords"]
        gw_coords = sim_nodes[gw_cluster]["coords"]
        conn_coords = [c_coords, gw_coords]
        conn_lanes = max(1, len(agg["raw_gws"]))
        if conn_lanes > 1:
            deduped_connector_merges += (conn_lanes - 1)

        if agg["can_exit_block"]:
            add_directed_edge(
                u=cid_str,
                v=gw_cluster,
                coords=conn_coords,
                speed_limit=30,
                lanes_count=conn_lanes,
                turn_lanes_tag=None,
                highway_class="connector",
                road_name="Łącznik osiedlowy",
            )
        if agg["can_enter_block"]:
            add_directed_edge(
                u=gw_cluster,
                v=cid_str,
                coords=list(reversed(conn_coords)),
                speed_limit=30,
                lanes_count=conn_lanes,
                turn_lanes_tag=None,
                highway_class="connector",
                road_name="Łącznik osiedlowy",
            )

    if filtered_motorway_connectors > 0:
        print(f"[-] Access control filter: removed {filtered_motorway_connectors} illegal connectors leading directly into motorways/freeways.")
    if filtered_ext_entry_connectors > 0:
        print(f"[-] Boundary filter: removed {filtered_ext_entry_connectors} connectors attached to external_entry nodes.")
    if deduped_connector_merges > 0:
        print(f"[*] Deduplicated {deduped_connector_merges} parallel connector pairs sharing the same (centroid, intersection) nodes.")

    # Contract degree-2 transit nodes (consecutive 1-in-1-out or 2-way segments without junctions)
    print(f"[*] Contracting degree-2 transit nodes and unifying continuous segments...")
    sim_edges = contract_transit_nodes(
        sim_nodes=sim_nodes,
        sim_edges=sim_edges,
        pocket_default_length_m=pocket_default_length_m,
        edge_signals=edge_signals,
    )

    # Merge parallel directed road edges sharing the same (from_node, to_node) (e.g. slip lanes)
    sim_edges, parallel_merged = merge_parallel_road_edges(
        sim_nodes=sim_nodes,
        sim_edges=sim_edges,
        edge_signals=edge_signals,
    )
    if parallel_merged > 0:
        sim_edges = contract_transit_nodes(
            sim_nodes=sim_nodes,
            sim_edges=sim_edges,
            pocket_default_length_m=pocket_default_length_m,
            edge_signals=edge_signals,
        )

    # Relax degenerate uniform one-sided turn_lanes (e.g. ['right', 'right', 'right']) on collapsed roundabouts / multi-node junctions
    relax_simplified_junction_lane_turns(
        sim_nodes=sim_nodes,
        sim_edges=sim_edges,
        simplified_junction_cids=simplified_junction_cids,
    )

    # Stage 2: Detect traffic lights on finalized (vertex = intersection, edge = road) graph
    sig_count = assign_traffic_lights_from_approaches(
        sim_nodes=sim_nodes,
        sim_edges=sim_edges,
        edge_signals=edge_signals,
        signal_snap_radius_m=signal_snap_radius_m,
    )
    print(
        f"[*] Stage 2: Assigned traffic lights from approach edges (radius={signal_snap_radius_m}m): "
        f"{len(traffic_signal_set):,} raw OSM signals -> {sig_count:,} signalized junctions."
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


DEFAULT_CENTER_BBOX = (16.995, 51.088, 17.095, 51.132)


def plot_simulation_graph_preview(
    graph_data: dict,
    output_path: Path,
    dpi: int = 400,
    bbox: tuple = None,
    export_svg: bool = False,
):
    """
    Renders high-resolution visual preview of the finalized simulation graph:
    - Directed edges with hierarchy styling.
    - Highlighted Part B approach pockets near junctions.
    - Signalized vs non-signalized junctions.
    - Centroids and external entry gates.
    Supports optional geographic bbox crop (min_lon, min_lat, max_lon, max_lat),
    configurable DPI (default 400 -> 9600x9600 px), and optional vector SVG export.
    """
    import matplotlib
    if not os.environ.get("DISPLAY"):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    is_zoom = bbox is not None
    print(f"[*] Rendering simulation network preview ({'zoom' if is_zoom else 'full'}, dpi={dpi}) -> {output_path}...")
    fig, ax = plt.subplots(figsize=(24, 24), facecolor="#0b0f19")
    ax.set_facecolor("#0b0f19")

    nodes = graph_data["nodes"]
    edges = graph_data["edges"]
    node_coords_by_id = {n["id"]: n["coords"] for n in nodes}

    if bbox is not None:
        min_lon, min_lat, max_lon, max_lat = bbox
        margin_lon = 0.01 * (max_lon - min_lon)
        margin_lat = 0.01 * (max_lat - min_lat)

        def _in_box(lon: float, lat: float) -> bool:
            return (
                min_lon - margin_lon <= lon <= max_lon + margin_lon
                and min_lat - margin_lat <= lat <= max_lat + margin_lat
            )
    else:
        def _in_box(lon: float, lat: float) -> bool:
            return True

    # 1. Plot Part A segments (Main arterial cruise paths)
    arterial_lines = []
    connector_lines = []
    pocket_lines = []

    for e in edges:
        coords = e["coords"]
        draw_coords = list(coords)
        if len(draw_coords) >= 2:
            u_pt = node_coords_by_id.get(e.get("from_node"))
            v_pt = node_coords_by_id.get(e.get("to_node"))
            if u_pt is not None:
                draw_coords[0] = u_pt
            if v_pt is not None:
                draw_coords[-1] = v_pt
        if bbox is not None and not any(_in_box(pt[0], pt[1]) for pt in draw_coords):
            continue
        if e.get("highway") == "connector":
            connector_lines.append(draw_coords)
        else:
            arterial_lines.append(draw_coords)
            if len(draw_coords) >= 2:
                pocket_lines.append([draw_coords[-2], draw_coords[-1]])

    conn_lw = 0.85 if is_zoom else 0.45
    art_lw = 1.35 if is_zoom else 0.75
    pocket_lw = 2.2 if is_zoom else 1.35

    # Draw connectors (dashed muted teal)
    if connector_lines:
        lc_conn = LineCollection(
            connector_lines,
            colors="#14b8a6",
            linewidths=conn_lw,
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
            linewidths=art_lw,
            alpha=0.78,
            zorder=3,
            label="Krawędzie główne (Part A)",
        )
        ax.add_collection(lc_art)

    # Draw approach pockets (golden highlight near intersection)
    if pocket_lines:
        lc_pockets = LineCollection(
            pocket_lines,
            colors="#fbbf24",
            linewidths=pocket_lw,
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
        if not _in_box(lon, lat):
            continue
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

    s_prio = 12 if is_zoom else 4
    s_merge = 20 if is_zoom else 10
    s_sig = 26 if is_zoom else 12
    s_cent = 22 if is_zoom else 9
    s_entry = 42 if is_zoom else 26
    edge_lw = 0.55 if is_zoom else 0.35

    # Scatter points
    if priority_x:
        ax.scatter(priority_x, priority_y, c="#38bdf8", s=s_prio, alpha=0.78, zorder=5, label="Skrzyżowania ustąp pierwszeństwa (miejskie)")
    if merge_x:
        ax.scatter(merge_x, merge_y, c="#f59e0b", marker="D", edgecolors="#ffffff", linewidths=edge_lw, s=s_merge, zorder=6, label="Węzły autostradowe / łącznice (merge/diverge)")
    if signals_x:
        ax.scatter(signals_x, signals_y, c="#ef4444", edgecolors="#ffffff", linewidths=edge_lw, s=s_sig, zorder=7, label="Skrzyżowania z sygnalizacją świetlną")
    if centroids_x:
        ax.scatter(centroids_x, centroids_y, c="#22c55e", marker="D", s=s_cent, alpha=0.85, zorder=8, label="Centroidy kwartałów osiedlowych (C)")
    if entries_x:
        ax.scatter(entries_x, entries_y, c="#c084fc", marker="s", edgecolors="#ffffff", linewidths=0.7, s=s_entry, zorder=9, label="Wjazdy zewnętrzne aglomeracji (E)")

    # Title & Legend
    meta = graph_data.get("metadata", {})
    scope_label = "CENTRUM / ŚRÓDMIEŚCIE" if is_zoom else "CAŁA SIEĆ"
    title_text = (
        f"WROCŁAW ({scope_label}) — GRAF SYMULACYJNY DLA SILNIKA MEZOSKOPOWEGO (C++)\n"
        f"Węzły: {meta.get('total_nodes', 0):,} (Sygnalizowane: {meta.get('signalized_intersections', 0):,}, "
        f"Ustąp pierwszeństwa: {meta.get('priority_intersections', 0):,}, "
        f"Węzły autostradowe: {meta.get('motorway_junctions_merge_diverge', 0):,}, "
        f"Centroidy: {meta.get('total_centroids', 0):,}, Wjazdy: {meta.get('total_external_entries', 0):,}) | "
        f"Krawędzie: {meta.get('total_edges', 0):,} (Z wlotami Część B: {meta.get('default_pocket_length_m', 50.0):.0f} m)"
    )
    ax.set_title(title_text, color="#f1f5f9", fontsize=14, pad=18, fontweight="bold")

    if bbox is not None:
        ax.set_xlim(bbox[0], bbox[2])
        ax.set_ylim(bbox[1], bbox[3])
        mid_lat = 0.5 * (bbox[1] + bbox[3])
    else:
        ax.autoscale()
        mid_lat = 51.1098

    ax.set_aspect(1.0 / math.cos(math.radians(mid_lat)), adjustable="datalim")
    ax.grid(True, color="#1e293b", linestyle=":", linewidth=0.5, alpha=0.6)
    ax.tick_params(colors="#94a3b8", labelsize=9)

    legend = ax.legend(
        loc="lower left",
        facecolor="#0f172a",
        edgecolor="#334155",
        labelcolor="#f8fafc",
        fontsize=10,
        framealpha=0.92,
    )
    legend.get_frame().set_linewidth(1.0)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(output_path, dpi=dpi, facecolor=fig.get_facecolor())
    if export_svg:
        svg_path = output_path.with_suffix(".svg")
        plt.savefig(svg_path, format="svg", facecolor=fig.get_facecolor())
        print(f"[+] Vector SVG saved: {svg_path} ({svg_path.stat().st_size / (1024 * 1024):.2f} MB)")
    plt.close(fig)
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
        help="Generate high-resolution visualization preview PNG (full + city center zoom).",
    )
    parser.add_argument(
        "--preview-dpi",
        type=int,
        default=400,
        help="Resolution DPI for preview PNGs (default: 400 -> 9600x9600 px).",
    )
    parser.add_argument(
        "--preview-bbox",
        type=str,
        default=None,
        help="Optional geographic zoom bbox: min_lon,min_lat,max_lon,max_lat (e.g. 16.995,51.088,17.095,51.132).",
    )
    parser.add_argument(
        "--preview-svg",
        action="store_true",
        help="Also export a scalable vector SVG preview alongside the PNG.",
    )
    parser.add_argument(
        "--plot-only",
        action="store_true",
        help="Skip rebuilding the graph and render previews directly from existing --output JSON.",
    )

    args = parser.parse_args()

    parsed_bbox = None
    if args.preview_bbox:
        parts = [float(x.strip()) for x in args.preview_bbox.split(",")]
        if len(parts) != 4:
            parser.error("--preview-bbox must have 4 comma-separated floats: min_lon,min_lat,max_lon,max_lat")
        parsed_bbox = tuple(parts)

    if args.plot_only:
        if not args.output.exists():
            print(f"[!] Error: Output simulation JSON not found for --plot-only: {args.output}")
            sys.exit(1)
        print(f"[*] Reading existing simulation network from: {args.output}...")
        with open(args.output, "r", encoding="utf-8") as f:
            sim_graph = json.load(f)
    else:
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

    if args.plot_preview or args.plot_only:
        if parsed_bbox is not None:
            plot_simulation_graph_preview(
                sim_graph,
                args.preview,
                dpi=args.preview_dpi,
                bbox=parsed_bbox,
                export_svg=args.preview_svg,
            )
        else:
            plot_simulation_graph_preview(
                sim_graph,
                args.preview,
                dpi=args.preview_dpi,
                bbox=None,
                export_svg=args.preview_svg,
            )
            center_preview = args.preview.with_name(args.preview.stem + "_center.png")
            plot_simulation_graph_preview(
                sim_graph,
                center_preview,
                dpi=args.preview_dpi,
                bbox=DEFAULT_CENTER_BBOX,
                export_svg=args.preview_svg,
            )

    print("\n[OK] Simulation network generation finished successfully.")


if __name__ == "__main__":
    main()
