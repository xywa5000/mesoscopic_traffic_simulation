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
):
    """
    Clusters candidate intersection nodes into logical junctions using spatial grid indexing:
    - Nodes are only grouped if distance <= cluster_radius_m
    - AND they share the EXACT same elevation layer.
    """
    # Cell size in degrees (~20m)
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

    visited = set()
    clusters = []

    for nid in valid_nids:
        if nid in visited:
            continue

        lon_a, lat_a = nodes_coords[nid]
        layer_a = node_layers.get(nid, 0)
        gx = int(lon_a / cell_size_deg)
        gy = int(lat_a / cell_size_deg)

        group = [nid]
        visited.add(nid)

        # Check 3x3 neighboring cells on the exact same layer
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                cell_key = (layer_a, gx + dx, gy + dy)
                if cell_key not in grid:
                    continue
                for other_nid in grid[cell_key]:
                    if other_nid in visited:
                        continue
                    lon_b, lat_b = nodes_coords[other_nid]
                    if haversine_distance(lon_a, lat_a, lon_b, lat_b) <= cluster_radius_m:
                        group.append(other_nid)
                        visited.add(other_nid)

        avg_lon = sum(nodes_coords[n][0] for n in group) / len(group)
        avg_lat = sum(nodes_coords[n][1] for n in group) / len(group)
        has_signals = any(n in traffic_signal_nids for n in group)

        clusters.append({
            "member_node_ids": group,
            "layer": layer_a,
            "lon": avg_lon,
            "lat": avg_lat,
            "has_traffic_lights": has_signals,
        })

    return clusters


def build_simulation_graph(
    contracted_data: dict,
    cluster_radius_m: float = 20.0,
    pocket_default_length_m: float = 50.0,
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
    way_endpoints = set()

    for w in skeleton_ways:
        layer = w.get("layer", 1 if w.get("is_bridge", False) else 0)
        nids = w["node_ids"]
        if nids:
            way_endpoints.add(nids[0])
            way_endpoints.add(nids[-1])
        for nid in nids:
            node_layers[nid] = max(node_layers.get(nid, 0), layer)
            node_way_count[nid] += 1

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

    print(f"[*] Clustering {len(candidate_nids):,} candidate junction nodes (radius={cluster_radius_m}m)...")
    clusters = cluster_intersection_nodes(
        candidate_node_ids=candidate_nids,
        nodes_coords=nodes_coords,
        node_layers=node_layers,
        traffic_signal_nids=traffic_signal_set,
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
        oneway_val = str(w.get("oneway", "")).strip().lower()
        maxspeed_val = w.get("maxspeed")
        lanes_val = w.get("lanes")
        turn_lanes_val = w.get("turn_lanes")

        # Determine oneway
        if oneway_val in ("yes", "1", "true"):
            is_oneway = True
            is_reverse = False
        elif oneway_val in ("-1", "reverse"):
            is_oneway = True
            is_reverse = True
        elif hw in ("motorway", "motorway_link"):
            is_oneway = (oneway_val != "no")
            is_reverse = False
        else:
            is_oneway = False
            is_reverse = False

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
                            turn_lanes_tag=turn_lanes_val,
                            highway_class=hw,
                            road_name=name,
                        )
                    if not is_oneway or is_reverse:
                        # Add reverse directed edge
                        rev_coords = list(reversed(sub_coords))
                        add_directed_edge(
                            u=v_cluster,
                            v=u_cluster,
                            coords=rev_coords,
                            speed_limit=speed_limit,
                            lanes_count=lanes_count,
                            turn_lanes_tag=turn_lanes_val,
                            highway_class=hw,
                            road_name=name,
                        )

                # Reset sub-segment
                sub_nids = [nid]
                sub_coords = [coords[i]]

    # Connect residential centroids via radial connector edges
    print(f"[*] Integrating {len(connectors):,} residential centroid connectors...")
    for c in connectors:
        c_from = c.get("from")
        gw_nid = c.get("to") or c.get("gateway_node_id")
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

    # Calculate clockwise azimuthal topology for every node
    print("[*] Computing azimuthal clockwise topology for intersection nodes...")
    for nid, node in sim_nodes.items():
        bearings = node.pop("_incident_bearings", {})
        # Sort incident edges clockwise by angle
        sorted_edges = sorted(bearings.keys(), key=lambda eid: bearings[eid])
        node["topology_clockwise"] = sorted_edges

    # Remove isolated nodes (no incoming or outgoing edges)
    active_nodes = [
        n for n in sim_nodes.values()
        if (len(n["incoming_edge_ids"]) > 0 or len(n["outgoing_edge_ids"]) > 0)
    ]

    print(f"[+] Simulation graph constructed: {len(active_nodes):,} active nodes, {len(sim_edges):,} directed edges.")

    # Export structure matching our approved JSON specification
    output_dict = {
        "metadata": {
            "network_name": "wroclaw_simulation_network",
            "cluster_radius_m": cluster_radius_m,
            "default_pocket_length_m": pocket_default_length_m,
            "total_nodes": len(active_nodes),
            "total_edges": len(sim_edges),
            "total_intersections": sum(1 for n in active_nodes if n["type"] == "intersection"),
            "total_external_entries": sum(1 for n in active_nodes if n["type"] == "external_entry"),
            "total_centroids": sum(1 for n in active_nodes if n["type"] == "centroid"),
            "signalized_intersections": sum(1 for n in active_nodes if n.get("has_traffic_lights")),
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
        elif n.get("has_traffic_lights"):
            signals_x.append(lon)
            signals_y.append(lat)
        else:
            priority_x.append(lon)
            priority_y.append(lat)

    # Scatter points
    if priority_x:
        ax.scatter(priority_x, priority_y, c="#60a5fa", s=14, alpha=0.75, zorder=5, label="Skrzyżowania ustąp pierwszeństwa")
    if signals_x:
        ax.scatter(signals_x, signals_y, c="#ef4444", edgecolors="#ffffff", linewidths=0.6, s=32, zorder=6, label="Skrzyżowania z sygnalizacją świetlną")
    if centroids_x:
        ax.scatter(centroids_x, centroids_y, c="#22c55e", marker="D", s=18, alpha=0.8, zorder=7, label="Centroidy kwartałów osiedlowych (C)")
    if entries_x:
        ax.scatter(entries_x, entries_y, c="#a855f7", marker="s", edgecolors="#ffffff", linewidths=0.8, s=48, zorder=8, label="Wjazdy zewnętrzne aglomeracji (E)")

    # Title & Legend
    meta = graph_data.get("metadata", {})
    title_text = (
        f"WROCŁAW — GRAF SYMULACYJNY DLA SILNIKA MEZOSKOPOWEGO (C++)\n"
        f"Węzły: {meta.get('total_nodes', 0):,} (Sygnalizowane: {meta.get('signalized_intersections', 0):,}, "
        f"Centroidy: {meta.get('total_centroids', 0):,}, Wjazdy: {meta.get('total_external_entries', 0):,}) | "
        f"Krawędzie skierowane: {meta.get('total_edges', 0):,} (Z wlotami Część B: 50 m)"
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
        default=20.0,
        help="Intersection clustering radius in meters (default: 20.0m)",
    )
    parser.add_argument(
        "--pocket-length",
        type=float,
        default=50.0,
        help="Default approach pocket (Part B) length in meters (default: 50.0m)",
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
