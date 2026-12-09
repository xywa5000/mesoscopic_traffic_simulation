#!/usr/bin/env python3
"""
scripts/data_prep/contract_network.py

Performs planar face-based topological network contraction (super-node / centroid aggregation):
1. Takes the arterial skeleton network (<= skeleton level X, e.g. tertiary).
2. Computes the planar faces (enclosed blocks/polygons) of the skeleton network using polygonization.
3. For each planar face containing minor streets (<= minor level Y, e.g. residential):
   - Computes EXACTLY ONE centroid super-node strictly inside the face.
   - Identifies intersection points where minor streets meet the surrounding skeleton boundary.
   - Clusters/deduplicates nearby boundary points (anti-fan filter) so a street entrance is ONE gateway,
     not a comb of 20 shape nodes along a curve.
   - Draws clean radial connectors from the face centroid to the distinct boundary gateways.
4. Detects and marks all external map entry corridors (where highways/arteries cross the bounding box border).
5. Exports the simplified graph for C++ simulation and generates a high-resolution preview.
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

DEFAULT_INPUT = PROJECT_ROOT / "data" / "raw" / "wroclaw_roads.osm.pbf"
FALLBACK_INPUT = PROJECT_ROOT / "data" / "raw" / "wroclaw.osm.pbf"
DEFAULT_OUTPUT_DIR = PROJECT_ROOT / "data" / "processed"
DEFAULT_PREVIEW_DIR = PROJECT_ROOT / "data" / "outputs"


def haversine_distance(lon1: float, lat1: float, lon2: float, lat2: float) -> float:
    """Distance in meters between two coordinates."""
    r = 6371000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    delta_phi = math.radians(lat2 - lat1)
    delta_lambda = math.radians(lon2 - lon1)

    a = (math.sin(delta_phi / 2.0) ** 2 +
         math.cos(phi1) * math.cos(phi2) * math.sin(delta_lambda / 2.0) ** 2)
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def filter_largest_connected_component(skeleton_ways: list, nodes: dict):
    """
    Finds connected components of the skeleton network and keeps only the Largest Connected Component (LCC).
    Drops isolated peripheral islands (e.g. disconnected loops south of highway A4).
    Returns:
        retained_ways: list of ways in LCC
        lcc_node_ids: set of node IDs in LCC
        dropped_info: list of metadata dicts for pruned components
    """
    adj = defaultdict(set)
    for w in skeleton_ways:
        nids = w["node_ids"]
        for i in range(len(nids) - 1):
            adj[nids[i]].add(nids[i + 1])
            adj[nids[i + 1]].add(nids[i])

    visited = set()
    components = []
    for start in adj:
        if start not in visited:
            comp = set()
            queue = [start]
            visited.add(start)
            while queue:
                curr = queue.pop()
                comp.add(curr)
                for nbr in adj[curr]:
                    if nbr not in visited:
                        visited.add(nbr)
                        queue.append(nbr)
            components.append(comp)

    if len(components) <= 1:
        print("[*] Skeleton network is fully connected (1 component).")
        return skeleton_ways, set(adj.keys()), []

    components.sort(key=len, reverse=True)
    lcc = components[0]

    dropped_info = []
    for idx, comp in enumerate(components[1:], start=2):
        c_ways = [w for w in skeleton_ways if w["node_ids"][0] in comp]
        coords = [nodes[n] for n in comp if n in nodes]
        if coords:
            min_lon = min(c[0] for c in coords)
            max_lon = max(c[0] for c in coords)
            min_lat = min(c[1] for c in coords)
            max_lat = max(c[1] for c in coords)
            bbox_str = f"lon [{min_lon:.4f}, {max_lon:.4f}], lat [{min_lat:.4f}, {max_lat:.4f}]"
        else:
            bbox_str = "n/a"

        dropped_info.append({
            "component_id": idx,
            "nodes_count": len(comp),
            "ways_count": len(c_ways),
            "bbox": bbox_str,
        })

    retained_ways = [w for w in skeleton_ways if w["node_ids"][0] in lcc]

    print(f"[*] Graph Connectivity Analysis: Found {len(components)} skeleton components.")
    print(f"    [+] Retained Largest Connected Component (LCC): {len(retained_ways):,} ways, {len(lcc):,} nodes")
    print(f"    [-] Pruned {len(components) - 1} disconnected peripheral island(s):")
    for info in dropped_info:
        print(f"        - Island #{info['component_id']}: {info['ways_count']} ways, {info['nodes_count']} nodes ({info['bbox']})")

    return retained_ways, lcc, dropped_info


def cluster_gateways(
    gateway_nodes: list,
    nodes_dict: dict,
    cluster_radius_m: float = 45.0,
    gw_names: dict = None,
    minor_adj: dict = None,
) -> list:
    """
    Deduplicates and clusters gateway nodes ONLY when they belong to the same
    divided street entrance (same street name within cluster_radius_m, or
    connected within <= 2 hops in minor_adj and <= 15m apart).
    Distinct nearby residential streets are kept separate to preserve road-network
    connection count.
    Returns a list of representative gateway node IDs (or merged groups if gw_names/minor_adj used).
    """
    if not gateway_nodes:
        return []

    valid_nodes = sorted(
        (nid for nid in set(gateway_nodes) if nid in nodes_dict),
        key=lambda x: str(x),
    )
    if len(valid_nodes) <= 1:
        return valid_nodes

    def _same_entrance(nid_a, nid_b, dist_m: float) -> bool:
        if gw_names is None and minor_adj is None:
            return dist_m <= cluster_radius_m
        names_a = (gw_names or {}).get(nid_a, set())
        names_b = (gw_names or {}).get(nid_b, set())
        if names_a and names_b and (names_a & names_b):
            return dist_m <= cluster_radius_m
        if minor_adj is not None and dist_m <= 15.0:
            nbrs_a = minor_adj.get(nid_a, set())
            if nid_b in nbrs_a:
                return True
            for mid in nbrs_a:
                if nid_b in minor_adj.get(mid, set()):
                    return True
        return False

    clusters = []
    used = set()

    for i, nid_a in enumerate(valid_nodes):
        if nid_a in used:
            continue
        cluster = [nid_a]
        used.add(nid_a)
        lon_a, lat_a = nodes_dict[nid_a]

        for nid_b in valid_nodes[i + 1:]:
            if nid_b in used:
                continue
            lon_b, lat_b = nodes_dict[nid_b]
            d = haversine_distance(lon_a, lat_a, lon_b, lat_b)
            if _same_entrance(nid_a, nid_b, d):
                cluster.append(nid_b)
                used.add(nid_b)
        clusters.append(cluster)

    return [c[0] for c in clusters]


def split_minor_ways_at_skeleton(minor_ways: list, skeleton_node_ids: set) -> list:
    """
    Slices any minor_way at intermediate skeleton nodes so each sub-segment
    belongs cleanly to a single urban block face without straddling boundaries.
    """
    split_ways = []
    for w in minor_ways:
        nids = w.get("node_ids", [])
        coords = w.get("coords", [])
        if len(nids) < 2 or len(coords) != len(nids):
            continue

        start_idx = 0
        for i in range(1, len(nids)):
            if nids[i] in skeleton_node_ids or i == len(nids) - 1:
                if i > start_idx:
                    sub_w = dict(w)
                    sub_w["node_ids"] = nids[start_idx:i + 1]
                    sub_w["coords"] = coords[start_idx:i + 1]
                    split_ways.append(sub_w)
                start_idx = i
    return split_ways


def extract_face_gateways(
    f_ways: list,
    allowed_skeleton_nids: set,
    nodes_dict: dict,
    cluster_radius_m: float = 45.0,
) -> list:
    """
    Extracts skeleton gateway connections for a block's minor streets, preserving
    the real street connection count and oneway directionality (can_enter_block / can_exit_block).
    Returns list of dicts: {"node_id", "can_enter_block", "can_exit_block"}.
    """
    if not f_ways:
        return []

    minor_adj = defaultdict(set)
    gw_names = defaultdict(set)
    gw_dirs = {}  # nid -> [can_enter, can_exit]

    for w in f_ways:
        nids = w.get("node_ids", [])
        if len(nids) < 2:
            continue

        ow_val = str(w.get("oneway") or "").strip().lower()
        is_ow = ow_val in ("yes", "1", "true", "-1", "reverse")
        is_rev = ow_val in ("-1", "reverse")
        w_name = w.get("name")

        for i in range(len(nids) - 1):
            a, b = nids[i], nids[i + 1]
            minor_adj[a].add(b)
            minor_adj[b].add(a)

        for i, nid in enumerate(nids):
            if nid not in allowed_skeleton_nids or nid not in nodes_dict:
                continue
            if w_name:
                gw_names[nid].add(w_name)
            entry = gw_dirs.setdefault(nid, [False, False])

            # Segment going out from skeleton node into block (nid -> nids[i+1])
            if i + 1 < len(nids):
                if not is_ow:
                    entry[0] = True
                    entry[1] = True
                elif not is_rev:
                    entry[0] = True
                else:
                    entry[1] = True

            # Segment coming from block into skeleton node (nids[i-1] -> nid)
            if i - 1 >= 0:
                if not is_ow:
                    entry[0] = True
                    entry[1] = True
                elif not is_rev:
                    entry[1] = True
                else:
                    entry[0] = True

    if not gw_dirs:
        return []

    raw_gws = sorted(gw_dirs.keys(), key=lambda x: str(x))

    def _same_entrance(nid_a, nid_b, dist_m: float) -> bool:
        na = gw_names.get(nid_a, set())
        nb = gw_names.get(nid_b, set())
        if na and nb and (na & nb):
            return dist_m <= cluster_radius_m
        if dist_m <= 15.0:
            nbrs_a = minor_adj.get(nid_a, set())
            if nid_b in nbrs_a:
                return True
            for mid in nbrs_a:
                if nid_b in minor_adj.get(mid, set()):
                    return True
        return False

    used = set()
    result = []
    for i, nid_a in enumerate(raw_gws):
        if nid_a in used:
            continue
        used.add(nid_a)
        can_enter, can_exit = gw_dirs[nid_a]
        lon_a, lat_a = nodes_dict[nid_a]

        for nid_b in raw_gws[i + 1:]:
            if nid_b in used:
                continue
            lon_b, lat_b = nodes_dict[nid_b]
            d = haversine_distance(lon_a, lat_a, lon_b, lat_b)
            if _same_entrance(nid_a, nid_b, d):
                used.add(nid_b)
                can_enter = can_enter or gw_dirs[nid_b][0]
                can_exit = can_exit or gw_dirs[nid_b][1]

        result.append({
            "node_id": nid_a,
            "can_enter_block": can_enter,
            "can_exit_block": can_exit,
        })

    return result


def cluster_entry_points(entry_nodes: list, nodes_dict: dict, cluster_radius_m: float = 180.0) -> list:
    """
    Groups external entry points belonging to the same dual-carriageway highway corridor
    (e.g. inbound/outbound lanes separated by wide medians up to 180m, such as S5 in the north or DK35 in the south).
    Returns list of dicts with midpoint coordinate and member node IDs.
    """
    valid_nodes = [nid for nid in entry_nodes if nid in nodes_dict]
    used = set()
    corridors = []

    for i, nid_a in enumerate(valid_nodes):
        if nid_a in used:
            continue
        group = [nid_a]
        used.add(nid_a)
        lon_a, lat_a = nodes_dict[nid_a]

        for nid_b in valid_nodes[i + 1:]:
            if nid_b in used:
                continue
            lon_b, lat_b = nodes_dict[nid_b]
            if haversine_distance(lon_a, lat_a, lon_b, lat_b) <= cluster_radius_m:
                group.append(nid_b)
                used.add(nid_b)

        avg_lon = sum(nodes_dict[n][0] for n in group) / len(group)
        avg_lat = sum(nodes_dict[n][1] for n in group) / len(group)
        corridors.append({
            "lon": avg_lon,
            "lat": avg_lat,
            "node_ids": group,
            "primary_node_id": group[0],
        })

    return corridors


def load_network_from_pbf(pbf_path: Path, max_rank: int):
    """Extracts nodes and ways from PBF up to max_rank."""
    import osmium

    class NetworkExtractor(osmium.SimpleHandler):
        def __init__(self):
            super().__init__()
            self.nodes = {}
            self.ways = []
            self.traffic_signals = set()
            self.traffic_signal_directions = {}

        def node(self, n):
            if n.tags.get("highway") == "traffic_signals":
                self.traffic_signals.add(n.id)
                sig_dir = n.tags.get("traffic_signals:direction")
                if sig_dir:
                    self.traffic_signal_directions[n.id] = sig_dir.strip().lower()

        def way(self, w):
            hw = w.tags.get("highway")
            if not hw:
                return

            matched_rank = None
            for key, val in ROAD_HIERARCHY_LEVELS.items():
                if hw in val["tags"]:
                    matched_rank = val["rank"]
                    break

            if matched_rank is None or matched_rank > max_rank:
                return

            coords = []
            node_ids = []
            for n in w.nodes:
                try:
                    coords.append((n.lon, n.lat))
                    node_ids.append(n.ref)
                    if n.ref not in self.nodes:
                        self.nodes[n.ref] = (n.lon, n.lat)
                except osmium.InvalidLocationError:
                    pass

            is_bridge = False
            br = w.tags.get("bridge")
            if br and br not in ("no", "none", "0"):
                is_bridge = True
            name = w.tags.get("name")
            if name and any(name.strip().lower().startswith(p) for p in ["most ", "mosty ", "estakada ", "wiadukt ", "kładka "]):
                is_bridge = True
            if w.tags.get("man_made") == "bridge":
                is_bridge = True

            oneway = w.tags.get("oneway")
            junction = w.tags.get("junction")
            lanes = w.tags.get("lanes")
            turn_lanes = w.tags.get("turn:lanes") or w.tags.get("turn:lanes:forward")
            turn_lanes_backward = w.tags.get("turn:lanes:backward")
            maxspeed = w.tags.get("maxspeed")
            layer_tag = w.tags.get("layer")
            layer = 0
            if layer_tag:
                try:
                    layer = int(layer_tag)
                except ValueError:
                    layer = 1 if is_bridge else 0
            elif is_bridge:
                layer = 1

            if len(coords) >= 2:
                self.ways.append({
                    "id": w.id,
                    "name": name,
                    "ref": w.tags.get("ref"),
                    "highway": hw,
                    "rank": matched_rank,
                    "is_bridge": is_bridge,
                    "oneway": oneway,
                    "junction": junction,
                    "lanes": lanes,
                    "turn_lanes": turn_lanes,
                    "turn_lanes_backward": turn_lanes_backward,
                    "maxspeed": maxspeed,
                    "layer": layer,
                    "node_ids": node_ids,
                    "coords": coords,
                })

    handler = NetworkExtractor()
    print(f"[*] Extracting network from: {pbf_path}...")
    handler.apply_file(str(pbf_path), locations=True, idx="flex_mem")
    print(f"[+] Loaded {len(handler.ways):,} ways, {len(handler.nodes):,} nodes, {len(handler.traffic_signals):,} traffic signals.")
    if len(handler.traffic_signals) == 0:
        print("[!] Warning: 0 traffic_signals found in PBF. Re-run `python scripts/data_prep/download_osm.py` to include `n/highway=traffic_signals`.")
    return handler.nodes, handler.ways, handler.traffic_signals, handler.traffic_signal_directions


def propagate_minor_signals_to_skeleton(
    minor_ways: list,
    skeleton_node_ids: set,
    nodes: dict,
    traffic_signals: set,
    max_dist_m: float = 45.0,
) -> set:
    """
    Propagates traffic_signals nodes mapped on minor/residential approach streets
    (up to max_dist_m along the street polyline) onto their skeleton gateway node.
    """
    if not traffic_signals or not minor_ways or max_dist_m <= 0.0:
        return set()

    import heapq

    minor_adj = defaultdict(list)
    for w in minor_ways:
        nids = w["node_ids"]
        for i in range(len(nids) - 1):
            u, v = nids[i], nids[i + 1]
            if u in nodes and v in nodes:
                d = haversine_distance(nodes[u][0], nodes[u][1], nodes[v][0], nodes[v][1])
                minor_adj[u].append((v, d))
                minor_adj[v].append((u, d))

    propagated = set()
    for sig_nid in traffic_signals:
        if sig_nid in skeleton_node_ids or sig_nid not in minor_adj:
            continue
        dist_map = {sig_nid: 0.0}
        heap = [(0.0, sig_nid)]
        while heap:
            cur_d, cur = heapq.heappop(heap)
            if cur_d > dist_map.get(cur, float("inf")):
                continue
            if cur in skeleton_node_ids:
                propagated.add(cur)
                continue
            for nbr, step_d in minor_adj[cur]:
                nd = cur_d + step_d
                if nd <= max_dist_m and nd < dist_map.get(nbr, float("inf")):
                    dist_map[nbr] = nd
                    heapq.heappush(heap, (nd, nbr))

    return propagated


def _polygon_effective_width_m(face) -> float:
    """
    Computes metric effective width (2 * area_m2 / perimeter_m) for a lon/lat Shapely polygon.
    For a long narrow median strip of width W, this approximates W in meters.
    """
    lat_rad = math.radians(face.centroid.y)
    m_per_deg_lon = 111320.0 * math.cos(lat_rad)
    m_per_deg_lat = 111320.0
    area_m2 = face.area * m_per_deg_lon * m_per_deg_lat

    def _ring_len_m(coords) -> float:
        pts = list(coords)
        return sum(
            math.hypot((pts[i + 1][0] - pts[i][0]) * m_per_deg_lon, (pts[i + 1][1] - pts[i][1]) * m_per_deg_lat)
            for i in range(len(pts) - 1)
        )

    perim_m = _ring_len_m(face.exterior.coords) + sum(_ring_len_m(r.coords) for r in face.interiors)
    if perim_m <= 1e-6:
        return 0.0
    return (2.0 * area_m2) / perim_m


def contract_network_planar_faces(
    nodes: dict,
    ways: list,
    skeleton_cutoff: str = "tertiary",
    minor_cutoff: str = "residential",
    cluster_radius_m: float = 45.0,
    entry_cluster_radius_m: float = 180.0,
    max_entry_border_dist_m: float = 1500.0,
    min_face_width_m: float = 25.0,
    min_internal_road_length_m: float = 60.0,
    filter_lcc: bool = True,
    traffic_signals: set = None,
    traffic_signal_directions: dict = None,
):
    """
    Planar-face network contraction and boundary entry detection:
    1. Polygonizes the skeleton network into urban blocks (faces).
    2. Groups all minor streets inside each face -> 1 centroid super-node.
    3. Connects to deduplicated/clustered gateways on the boundary of that face.
    4. Identifies external entry corridors on the map perimeter.
    """
    from shapely.geometry import LineString, Point, Polygon, MultiLineString
    from shapely.ops import polygonize, unary_union
    from shapely import STRtree

    skeleton_rank = ROAD_HIERARCHY_LEVELS[skeleton_cutoff]["rank"]
    minor_rank = ROAD_HIERARCHY_LEVELS[minor_cutoff]["rank"]

    # 1. Partition ways
    skeleton_ways = [w for w in ways if w["rank"] <= skeleton_rank]
    minor_ways = [w for w in ways if skeleton_rank < w["rank"] <= minor_rank]

    print(f"[*] Partitioned network:")
    print(f"    - Skeleton ways (<= {skeleton_cutoff}): {len(skeleton_ways):,}")
    print(f"    - Minor ways ({skeleton_cutoff} < rank <= {minor_cutoff}): {len(minor_ways):,}")

    # 1.5 Filter skeleton network: keep Largest Connected Component (LCC)
    dropped_islands_info = []
    if filter_lcc:
        skeleton_ways, lcc_node_ids, dropped_islands_info = filter_largest_connected_component(
            skeleton_ways, nodes
        )
        skeleton_node_ids = set(lcc_node_ids)
    else:
        skeleton_node_ids = set()
        for w in skeleton_ways:
            skeleton_node_ids.update(w["node_ids"])

    skeleton_lines = [LineString(w["coords"]) for w in skeleton_ways]

    # 2. Polygonize the urban skeleton network into Planar Faces (Blocks)
    # Access-controlled freeways (motorway / motorway_link) are excluded from face-bounding
    # because they are grade-separated (bridges/underpasses) and do not bound local pedestrian/urban blocks.
    urban_skeleton_ways = [
        w for w in skeleton_ways
        if w.get("highway") not in ("motorway", "motorway_link")
    ]
    urban_skeleton_node_ids = set()
    for w in urban_skeleton_ways:
        urban_skeleton_node_ids.update(w["node_ids"])

    urban_skeleton_lines = [LineString(w["coords"]) for w in urban_skeleton_ways]

    print("[*] Computing planar faces (polygonizing urban skeleton network, excluding freeways)...")
    merged_urban = unary_union(urban_skeleton_lines)
    faces = list(polygonize(merged_urban))
    print(f"[+] Found {len(faces):,} planar faces (enclosed blocks) in the urban skeleton.")

    valid_faces = []
    filtered_sliver_faces = 0
    for f in faces:
        if 0.0000005 < f.area < 0.05:  # ~5000 m2 up to ~50 km2 (excludes tiny median slivers)
            if min_face_width_m > 0.0 and _polygon_effective_width_m(f) < min_face_width_m:
                filtered_sliver_faces += 1
                continue
            valid_faces.append(f)
    print(
        f"[+] Retained {len(valid_faces):,} realistic urban block faces "
        f"(filtered {filtered_sliver_faces:,} narrow median/sliver faces < {min_face_width_m:.0f}m)."
    )

    # 3. Spatial indexing of faces
    face_tree = STRtree(valid_faces)

    # 4. Split minor ways at skeleton nodes and assign each segment to its true block face
    split_minor = split_minor_ways_at_skeleton(minor_ways, skeleton_node_ids)
    face_minor_ways = defaultdict(list)
    face_minor_nodes = defaultdict(set)
    unassigned_minor_ways = []

    for w in split_minor:
        line = LineString(w["coords"])
        mid_pt = line.interpolate(0.5, normalized=True)
        cand_idx = face_tree.query(line)

        chosen_idx = None
        for idx in cand_idx:
            if valid_faces[idx].contains(mid_pt):
                chosen_idx = idx
                break

        if chosen_idx is None:
            best_len = 1e-8
            for idx in cand_idx:
                inter_len = valid_faces[idx].intersection(line).length
                if inter_len > best_len:
                    best_len = inter_len
                    chosen_idx = idx

        if chosen_idx is not None:
            face_minor_ways[chosen_idx].append(w)
            face_minor_nodes[chosen_idx].update(w["node_ids"])
        else:
            unassigned_minor_ways.append(w)

    print(f"[*] Assigned minor streets to {len(face_minor_ways):,} distinct urban faces.")

    # 5. Build Centroids per Face + Clustered Gateways (Approach 2: River / Bridge Bisection)
    # Gateways are strictly restricted to urban roads (freeways/motorways are access-controlled!)
    skel_tree = STRtree(urban_skeleton_lines)
    contracted_centroids = []
    connector_edges = []
    retained_skeleton_nodes = {nid: nodes[nid] for nid in skeleton_node_ids if nid in nodes}
    internal_gateway_nodes = set()
    split_faces_count = 0
    filtered_short_centroids = 0

    for face_idx, f_ways in face_minor_ways.items():
        face = valid_faces[face_idx]
        internal_nids = face_minor_nodes[face_idx]

        # Gateways must be urban roads (primary/secondary/tertiary), NEVER freeways/motorways!
        raw_gateways = list(internal_nids.intersection(urban_skeleton_node_ids))
        if not raw_gateways:
            continue

        # Check if the boundary of this face contains bridges (e.g. crossing Odra, Oława, Widawa, Ślęza)
        cands = skel_tree.query(face.exterior)
        boundary_ways = []
        for c_i in cands:
            bw = urban_skeleton_ways[c_i]
            if face.exterior.intersection(urban_skeleton_lines[c_i]).length > 1e-6:
                boundary_ways.append(bw)

        has_bridge = any(bw.get("is_bridge", False) for bw in boundary_ways)
        sub_clusters = []

        if has_bridge:
            # Build local bank graph: minor ways + non-bridge skeleton boundary segments
            local_adj = defaultdict(set)
            for w in f_ways:
                nids = w["node_ids"]
                for i in range(len(nids) - 1):
                    local_adj[nids[i]].add(nids[i + 1])
                    local_adj[nids[i + 1]].add(nids[i])

            for bw in boundary_ways:
                if not bw.get("is_bridge", False):
                    nids = bw["node_ids"]
                    for i in range(len(nids) - 1):
                        local_adj[nids[i]].add(nids[i + 1])
                        local_adj[nids[i + 1]].add(nids[i])

            l_visited = set()
            for start in local_adj:
                if start not in l_visited:
                    c = set()
                    q = [start]
                    l_visited.add(start)
                    while q:
                        curr = q.pop()
                        c.add(curr)
                        for nbr in local_adj[curr]:
                            if nbr not in l_visited:
                                l_visited.add(nbr)
                                q.append(nbr)

                    c_m_nodes = c.intersection(internal_nids)
                    c_gws = c.intersection(urban_skeleton_node_ids)
                    if c_m_nodes and c_gws:
                        c_ways = [w for w in f_ways if any(nid in c_m_nodes for nid in w["node_ids"])]
                        c_gw_specs = extract_face_gateways(
                            f_ways=c_ways,
                            allowed_skeleton_nids=urban_skeleton_node_ids,
                            nodes_dict=nodes,
                            cluster_radius_m=cluster_radius_m,
                        )
                        if c_gw_specs:
                            sub_clusters.append({
                                "minor_ways": c_ways,
                                "minor_nodes": c_m_nodes,
                                "gateway_specs": c_gw_specs,
                                "gateways": [g["node_id"] for g in c_gw_specs],
                            })

        if len(sub_clusters) > 1:
            split_faces_count += 1
            # Multiple bank clusters (e.g. North bank vs South bank)
            for sc in sub_clusters:
                sc_minor_nodes = sc["minor_nodes"]
                sc_gw_specs = sc["gateway_specs"]
                sc_gws = sc["gateways"]
                sc_ways = sc["minor_ways"]

                # Centroid position: center of gravity of minor road nodes on this bank
                valid_sc_pts = [nodes[nid] for nid in sc_minor_nodes if nid in nodes]
                if valid_sc_pts:
                    c_lon = sum(p[0] for p in valid_sc_pts) / len(valid_sc_pts)
                    c_lat = sum(p[1] for p in valid_sc_pts) / len(valid_sc_pts)
                    if not face.contains(Point(c_lon, c_lat)):
                        # Fallback to the minor node closest to the center of gravity
                        best_p = min(
                            valid_sc_pts,
                            key=lambda p: (p[0] - c_lon)**2 + (p[1] - c_lat)**2
                        )
                        c_lon, c_lat = best_p[0], best_p[1]
                else:
                    rep_point = face.representative_point()
                    c_lon, c_lat = rep_point.x, rep_point.y

                total_len = sum(
                    haversine_distance(c[k][0], c[k][1], c[k + 1][0], c[k + 1][1])
                    for w in sc_ways
                    for c in [w["coords"]]
                    for k in range(len(c) - 1)
                )
                if total_len < min_internal_road_length_m:
                    filtered_short_centroids += 1
                    continue

                centroid_idx = len(contracted_centroids) + 1
                centroid_id = f"centroid_{centroid_idx}"
                short_id = f"C{centroid_idx}"

                seen_names = set()
                gw_street_names = []
                for gw_nid in sc_gws:
                    for w in skeleton_ways:
                        if gw_nid in w["node_ids"]:
                            nm = w.get("name")
                            if nm and nm not in seen_names:
                                seen_names.add(nm)
                                gw_street_names.append(nm)

                contracted_centroids.append({
                    "id": centroid_id,
                    "short_id": short_id,
                    "lon": c_lon,
                    "lat": c_lat,
                    "type": "face_centroid",
                    "bounding_streets": sorted(gw_street_names),
                    "internal_ways_count": len(sc_ways),
                    "internal_road_length_m": round(total_len, 2),
                    "gateway_count": len(sc_gws),
                    "gateway_node_ids": sc_gws,
                })

                for gw_spec in sc_gw_specs:
                    gw_nid = gw_spec["node_id"]
                    internal_gateway_nodes.add(gw_nid)
                    gw_lon, gw_lat = nodes[gw_nid]
                    dist = haversine_distance(c_lon, c_lat, gw_lon, gw_lat)
                    connector_edges.append({
                        "from": centroid_id,
                        "to": gw_nid,
                        "length_m": round(dist, 2),
                        "highway": "centroid_connector",
                        "can_enter_block": gw_spec["can_enter_block"],
                        "can_exit_block": gw_spec["can_exit_block"],
                        "coords": [(c_lon, c_lat), (gw_lon, gw_lat)],
                    })
        else:
            # Single centroid (normal face or minor streets only present on one bank)
            gw_specs = extract_face_gateways(
                f_ways=f_ways,
                allowed_skeleton_nids=urban_skeleton_node_ids,
                nodes_dict=nodes,
                cluster_radius_m=cluster_radius_m,
            )
            deduped_gateways = [g["node_id"] for g in gw_specs]
            if not deduped_gateways:
                continue

            total_len = sum(
                haversine_distance(c[k][0], c[k][1], c[k + 1][0], c[k + 1][1])
                for w in f_ways
                for c in [w["coords"]]
                for k in range(len(c) - 1)
            )
            if total_len < min_internal_road_length_m:
                filtered_short_centroids += 1
                continue

            rep_point = face.representative_point()
            c_lon, c_lat = rep_point.x, rep_point.y
            centroid_idx = len(contracted_centroids) + 1
            centroid_id = f"centroid_{centroid_idx}"
            short_id = f"C{centroid_idx}"

            seen_names = set()
            gw_street_names = []
            for gw_nid in deduped_gateways:
                for w in skeleton_ways:
                    if gw_nid in w["node_ids"]:
                        nm = w.get("name")
                        if nm and nm not in seen_names:
                            seen_names.add(nm)
                            gw_street_names.append(nm)

            contracted_centroids.append({
                "id": centroid_id,
                "short_id": short_id,
                "lon": c_lon,
                "lat": c_lat,
                "type": "face_centroid",
                "bounding_streets": sorted(gw_street_names),
                "internal_ways_count": len(f_ways),
                "internal_road_length_m": round(total_len, 2),
                "gateway_count": len(deduped_gateways),
                "gateway_node_ids": deduped_gateways,
            })

            for gw_spec in gw_specs:
                gw_nid = gw_spec["node_id"]
                internal_gateway_nodes.add(gw_nid)
                gw_lon, gw_lat = nodes[gw_nid]
                dist = haversine_distance(c_lon, c_lat, gw_lon, gw_lat)
                connector_edges.append({
                    "from": centroid_id,
                    "to": gw_nid,
                    "length_m": round(dist, 2),
                    "highway": "centroid_connector",
                    "can_enter_block": gw_spec["can_enter_block"],
                    "can_exit_block": gw_spec["can_exit_block"],
                    "coords": [(c_lon, c_lat), (gw_lon, gw_lat)],
                })

    # 6. Handle peripheral unassigned roads (restricted to urban skeleton nodes, never motorways!)
    if unassigned_minor_ways:
        p_adj = defaultdict(set)
        for w in unassigned_minor_ways:
            nids = w["node_ids"]
            for i in range(len(nids) - 1):
                p_adj[nids[i]].add(nids[i + 1])
                p_adj[nids[i + 1]].add(nids[i])

        p_visited = set()
        for start in p_adj:
            if start not in p_visited:
                comp = set()
                queue = [start]
                p_visited.add(start)
                while queue:
                    curr = queue.pop()
                    comp.add(curr)
                    for nbr in p_adj[curr]:
                        if nbr not in p_visited:
                            p_visited.add(nbr)
                            queue.append(nbr)

                comp_ways = [
                    w for w in unassigned_minor_ways
                    if any(nid in comp for nid in w["node_ids"])
                ]
                gw_specs = extract_face_gateways(
                    f_ways=comp_ways,
                    allowed_skeleton_nids=urban_skeleton_node_ids,
                    nodes_dict=nodes,
                    cluster_radius_m=cluster_radius_m,
                )
                deduped_gw = [g["node_id"] for g in gw_specs]
                if not deduped_gw:
                    continue

                valid_pts = [nodes[nid] for nid in comp if nid in nodes]
                if not valid_pts:
                    continue

                p_lon = sum(p[0] for p in valid_pts) / len(valid_pts)
                p_lat = sum(p[1] for p in valid_pts) / len(valid_pts)
                centroid_idx = len(contracted_centroids) + 1
                p_cid = f"centroid_{centroid_idx}"
                p_short_id = f"C{centroid_idx}"

                total_len = sum(
                    haversine_distance(c[k][0], c[k][1], c[k + 1][0], c[k + 1][1])
                    for w in comp_ways
                    for c in [w["coords"]]
                    for k in range(len(c) - 1)
                )
                interior_nodes = comp - skeleton_node_ids
                if total_len < min_internal_road_length_m or (not interior_nodes and total_len < 60.0):
                    filtered_short_centroids += 1
                    continue  # Skip short median-crossing slivers between skeleton carriageways

                contracted_centroids.append({
                    "id": p_cid,
                    "short_id": p_short_id,
                    "lon": p_lon,
                    "lat": p_lat,
                    "type": "peripheral_centroid",
                    "bounding_streets": [],
                    "internal_ways_count": len(comp_ways),
                    "internal_road_length_m": round(total_len, 2),
                    "gateway_count": len(deduped_gw),
                    "gateway_node_ids": deduped_gw,
                })

                for gw_spec in gw_specs:
                    gw_nid = gw_spec["node_id"]
                    internal_gateway_nodes.add(gw_nid)
                    gw_lon, gw_lat = nodes[gw_nid]
                    dist = haversine_distance(p_lon, p_lat, gw_lon, gw_lat)
                    connector_edges.append({
                        "from": p_cid,
                        "to": gw_nid,
                        "length_m": round(dist, 2),
                        "highway": "centroid_connector",
                        "can_enter_block": gw_spec["can_enter_block"],
                        "can_exit_block": gw_spec["can_exit_block"],
                        "coords": [(p_lon, p_lat), (gw_lon, gw_lat)],
                    })

    if filtered_short_centroids > 0:
        print(f"[-] Filtered {filtered_short_centroids:,} trivial centroids with < {min_internal_road_length_m:.0f}m of internal roads.")

    # 7. Identify External Map Entry Corridors (Wjazdy na mapę z zewnątrz)
    # Terminal endpoints (degree == 1 in the skeleton network) situated on or near the map boundary
    # are external entries/exits to the simulation. Internal dead ends (e.g. cul-de-sacs, ramps transitioning
    # to residential/service streets) located deep in the city are filtered out.
    skeleton_deg = defaultdict(set)
    for w in skeleton_ways:
        nids = w["node_ids"]
        for i in range(len(nids) - 1):
            skeleton_deg[nids[i]].add(nids[i + 1])
            skeleton_deg[nids[i + 1]].add(nids[i])

    skel_lons = [nodes[nid][0] for nid in skeleton_node_ids if nid in nodes]
    skel_lats = [nodes[nid][1] for nid in skeleton_node_ids if nid in nodes]
    min_lon, max_lon = min(skel_lons), max(skel_lons)
    min_lat, max_lat = min(skel_lats), max(skel_lats)

    all_deg1_nids = []
    ignored_internal_cul_de_sacs = 0
    for nid in skeleton_node_ids:
        if len(skeleton_deg[nid]) == 1 and nid in nodes:
            lon, lat = nodes[nid]
            d_lon_m = min(abs(lon - min_lon), abs(lon - max_lon)) * 111320.0 * math.cos(math.radians(lat))
            d_lat_m = min(abs(lat - min_lat), abs(lat - max_lat)) * 110574.0
            dist_to_border_m = min(d_lon_m, d_lat_m)
            if dist_to_border_m <= max_entry_border_dist_m:
                all_deg1_nids.append(nid)
            else:
                ignored_internal_cul_de_sacs += 1

    if ignored_internal_cul_de_sacs > 0:
        print(f"[*] External Entry Filter: Ignored {ignored_internal_cul_de_sacs} internal dead-end stubs (> {max_entry_border_dist_m:.0f}m from map boundary).")

    # Cluster dual-carriageway lanes (up to entry_cluster_radius_m to merge S5 on north and DK35 on south)
    corridors = cluster_entry_points(all_deg1_nids, nodes, cluster_radius_m=entry_cluster_radius_m)
    external_entries = []
    for i, corr in enumerate(corridors):
        primary_nid = corr["primary_node_id"]
        entry_hw = "arterial"
        entry_name = None
        entry_ref = None
        for w in skeleton_ways:
            if primary_nid in (w["node_ids"][0], w["node_ids"][-1]):
                entry_hw = w["highway"]
                entry_name = w.get("name")
                entry_ref = w.get("ref")
                break

        external_entries.append({
            "id": f"external_entry_{i + 1}",
            "short_id": f"E{i + 1}",
            "node_id": primary_nid,
            "node_ids": corr["node_ids"],
            "lon": corr["lon"],
            "lat": corr["lat"],
            "highway": entry_hw,
            "name": entry_name,
            "ref": entry_ref,
            "type": "external_boundary_entry",
        })

    print(f"\n[+] True Planar Contraction Summary:")
    print(f"    - Unique Centroid Super-Nodes created: {len(contracted_centroids):,}")
    print(f"    - Faces bisected across river bridges (Approach 2): {split_faces_count:,}")
    print(f"    - Internal Gateway Nodes (wloty z osiedli): {len(internal_gateway_nodes):,}")
    print(f"    - Clean Radial Connectors created: {len(connector_edges):,}")
    print(f"    - Filtered out internal dead ends (> {max_entry_border_dist_m:.0f}m from border): {ignored_internal_cul_de_sacs:,}")
    print(f"    - External Map Entry Gates on boundary roads: {len(external_entries):,}")

    return {
        "metadata": {
            "skeleton_level": skeleton_cutoff,
            "minor_level": minor_cutoff,
            "total_skeleton_ways": len(skeleton_ways),
            "total_centroids": len(contracted_centroids),
            "split_faces_across_bridges_count": split_faces_count,
            "total_internal_gateways": len(internal_gateway_nodes),
            "total_connectors": len(connector_edges),
            "total_external_entries": len(external_entries),
            "total_skeleton_nodes": len(retained_skeleton_nodes),
            "cluster_radius_m": cluster_radius_m,
            "max_entry_border_dist_m": max_entry_border_dist_m,
            "ignored_internal_cul_de_sacs_count": ignored_internal_cul_de_sacs,
            "pruned_disconnected_islands_count": len(dropped_islands_info),
            "pruned_islands": dropped_islands_info,
        },
        "skeleton_nodes": retained_skeleton_nodes,
        "skeleton_ways": [
            {
                "id": w["id"],
                "name": w.get("name"),
                "ref": w.get("ref"),
                "highway": w["highway"],
                "rank": w["rank"],
                "is_bridge": w.get("is_bridge", False),
                "oneway": w.get("oneway"),
                "junction": w.get("junction"),
                "lanes": w.get("lanes"),
                "turn_lanes": w.get("turn_lanes"),
                "turn_lanes_backward": w.get("turn_lanes_backward"),
                "maxspeed": w.get("maxspeed"),
                "layer": w.get("layer", 0),
                "node_ids": w["node_ids"],
                "coords": w["coords"],
            }
            for w in skeleton_ways
        ],
        "traffic_signals": sorted(
            (set(traffic_signals) & skeleton_node_ids)
            | propagate_minor_signals_to_skeleton(
                minor_ways=minor_ways,
                skeleton_node_ids=skeleton_node_ids,
                nodes=nodes,
                traffic_signals=set(traffic_signals),
            )
        ) if traffic_signals else [],
        "traffic_signal_directions": {
            str(nid): sig_dir
            for nid, sig_dir in (traffic_signal_directions or {}).items()
            if nid in skeleton_node_ids
        },
        "centroids": contracted_centroids,
        "internal_gateways": [
            {"node_id": nid, "lon": nodes[nid][0], "lat": nodes[nid][1]}
            for nid in internal_gateway_nodes if nid in nodes
        ],
        "external_entries": external_entries,
        "connectors": connector_edges,
    }


def plot_contracted_preview(simplified_graph: dict, output_path: Path):
    """
    Renders TWO visualizations:
    1. Clean preview (lines, connectors, centroids, entry gates).
    2. Labeled preview with IDs (C1..C389 for centroids, E1..E46 for external entries).
    """
    import matplotlib
    if not os.environ.get("DISPLAY"):
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D
    import matplotlib.patheffects as patheffects

    meta = simplified_graph["metadata"]
    centroids = simplified_graph["centroids"]
    entries = simplified_graph.get("external_entries", [])
    gateways = simplified_graph.get("internal_gateways", [])
    ways = simplified_graph["skeleton_ways"]
    connectors = simplified_graph["connectors"]

    labeled_path = output_path.with_name(
        output_path.stem.replace("_preview", "") + "_labeled.png"
    )

    for labeled, target_path in [(False, output_path), (True, labeled_path)]:
        print(f"[*] Rendering {'LABELED' if labeled else 'CLEAN'} preview -> {target_path}...")
        fig, ax = plt.subplots(figsize=(24, 24), facecolor="#0c0c0c")
        ax.set_facecolor("#0c0c0c")

        # 1. Skeleton ways (Arterial network)
        skeleton_lines = [w["coords"] for w in ways]
        lc_skeleton = LineCollection(
            skeleton_lines,
            colors="#2f70e0",
            linewidths=0.75,
            alpha=0.8,
            zorder=2,
        )
        ax.add_collection(lc_skeleton)

        # 2. Radial centroid connectors (Clean dashed lines)
        connector_lines = [c["coords"] for c in connectors]
        lc_connectors = LineCollection(
            connector_lines,
            colors="#e0a000",
            linewidths=0.5,
            linestyles="--",
            alpha=0.65,
            zorder=3,
        )
        ax.add_collection(lc_connectors)

        # 3. Internal Gateways on the skeleton
        gw_lons = [g["lon"] for g in gateways]
        gw_lats = [g["lat"] for g in gateways]
        if gw_lons:
            ax.scatter(
                gw_lons,
                gw_lats,
                color="#ffbe0b",
                s=5,
                alpha=0.8,
                zorder=4,
                edgecolors="none",
            )

        if not labeled:
            # Clean dots
            c_lons = [c["lon"] for c in centroids]
            c_lats = [c["lat"] for c in centroids]
            ax.scatter(
                c_lons,
                c_lats,
                color="#ff006e",
                s=14,
                alpha=0.95,
                zorder=5,
                edgecolors="white",
                linewidths=0.4,
            )

            ext_lons = [e["lon"] for e in entries]
            ext_lats = [e["lat"] for e in entries]
            if ext_lons:
                ax.scatter(
                    ext_lons,
                    ext_lats,
                    color="#00f5d4",
                    s=45,
                    alpha=1.0,
                    zorder=6,
                    edgecolors="white",
                    linewidths=1.0,
                )
        else:
            # Labeled version: small markers + text labels
            c_lons = [c["lon"] for c in centroids]
            c_lats = [c["lat"] for c in centroids]
            ax.scatter(c_lons, c_lats, color="#ff006e", s=10, alpha=0.75, zorder=5)

            ext_lons = [e["lon"] for e in entries]
            ext_lats = [e["lat"] for e in entries]
            if ext_lons:
                ax.scatter(ext_lons, ext_lats, color="#00f5d4", s=36, alpha=0.85, zorder=6)

            # Draw centroid labels (C1..C389)
            stroke = [patheffects.withStroke(linewidth=1.5, foreground="#0c0c0c")]
            for idx, c in enumerate(centroids):
                short_id = c.get("short_id", f"C{idx + 1}")
                ax.text(
                    c["lon"], c["lat"],
                    short_id,
                    color="#ff66a3",
                    fontsize=4.5,
                    fontweight="bold",
                    ha="center", va="center",
                    zorder=7,
                    path_effects=stroke,
                )

            # Draw external entry labels (E1..E46)
            ext_stroke = [patheffects.withStroke(linewidth=2.5, foreground="#0c0c0c")]
            for idx, e in enumerate(entries):
                short_id = e.get("short_id", f"E{idx + 1}")
                ax.text(
                    e["lon"], e["lat"],
                    short_id,
                    color="#00f5d4",
                    fontsize=8.5,
                    fontweight="heavy",
                    ha="center", va="center",
                    zorder=8,
                    path_effects=ext_stroke,
                    bbox=dict(boxstyle="round,pad=0.2", facecolor="#0c0c0c", edgecolor="#00f5d4", linewidth=1.0, alpha=0.92),
                )

        ax.autoscale()
        mid_lat = (
            sum(c["lat"] for c in centroids) / len(centroids)
            if centroids else 51.1
        )
        ax.set_aspect(1.0 / math.cos(math.radians(mid_lat)), adjustable="datalim")

        title_suffix = " [Z IDENTYFIKATORAMI / LABELED]" if labeled else " [PODGLĄD CZYSTY]"
        ax.set_title(
            f"Wrocław Contracted Traffic Network{title_suffix}\n"
            f"Centroids: {len(centroids):,} (C1–C{len(centroids)}) | "
            f"External Corridors: {len(entries):,} (E1–E{len(entries)})",
            color="white",
            fontsize=15,
            pad=16,
            fontweight="bold",
        )
        ax.tick_params(colors="gray", labelsize=9)
        for spine in ax.spines.values():
            spine.set_color("#252525")
        ax.grid(True, color="#181818", linestyle="--", linewidth=0.5, alpha=0.5)
        ax.set_xlabel("Longitude (°E)", color="gray", fontsize=10)
        ax.set_ylabel("Latitude (°N)", color="gray", fontsize=10)

        legend_handles = [
            Line2D([0], [0], color="#2f70e0", lw=1.5, label=f"Szkielet nadrzędny (<= {meta['skeleton_level']})"),
            Line2D([0], [0], color="#e0a000", lw=1.2, linestyle="--", label="Łączniki promieniowe (Radial Connectors)"),
            Line2D([0], [0], marker="o", color="#ff006e", lw=0, markersize=7, label=f"Centroid osiedla (C1–C{len(centroids)})"),
            Line2D([0], [0], marker="o", color="#ffbe0b", lw=0, markersize=3.5, label="Wloty z osiedla na szkielet (Internal Gateways)"),
            Line2D([0], [0], marker="o", color="#00f5d4", markeredgecolor="white", lw=0, markersize=8, label=f"Wjazdy zewnętrzne (E1–E{len(entries)})"),
        ]
        ax.legend(
            handles=legend_handles,
            loc="upper left",
            facecolor="#141414",
            edgecolor="#333333",
            labelcolor="white",
            fontsize=9.5,
            framealpha=0.95,
        )

        target_path.parent.mkdir(parents=True, exist_ok=True)
        plt.tight_layout()
        plt.savefig(target_path, dpi=400, facecolor=fig.get_facecolor(), edgecolor="none")
        plt.close(fig)
        print(f"[+] Preview saved successfully: {target_path}")


def main():
    parser = argparse.ArgumentParser(
        description="Contract enclosed minor street networks into centroid super-nodes using Planar Faces."
    )
    parser.add_argument(
        "--input", "-i",
        type=Path,
        default=None,
        help="Input .osm.pbf file (defaults to data/raw/wroclaw_roads.osm.pbf or wroclaw.osm.pbf)"
    )
    parser.add_argument(
        "--skeleton-level", "-s",
        choices=CUTOFF_CHOICES,
        default="tertiary",
        help="Higher-order arterial skeleton level (default: tertiary). Roads <= this level are preserved."
    )
    parser.add_argument(
        "--minor-level", "-m",
        choices=CUTOFF_CHOICES,
        default="residential",
        help="Maximum minor road level to aggregate into centroids (default: residential)."
    )
    parser.add_argument(
        "--output", "-o",
        type=Path,
        default=None,
        help="Path to output JSON file (defaults to data/processed/wroclaw_contracted_{skeleton}_{minor}.json)"
    )
    parser.add_argument(
        "--cluster-radius",
        type=float,
        default=45.0,
        help="Gateway clustering radius in meters to prevent fan artifacts along curves (default: 45m)."
    )
    parser.add_argument(
        "--entry-cluster-radius",
        type=float,
        default=180.0,
        help="Clustering radius in meters for external entry corridors to merge dual-carriageways (default: 180m)."
    )
    parser.add_argument(
        "--max-entry-border-dist",
        type=float,
        default=1500.0,
        help="Maximum distance in meters from the map boundary for external entry points (default: 1500m). Filters out internal dead ends."
    )
    parser.add_argument(
        "--keep-all-components",
        action="store_true",
        help="Disable LCC filtering and keep all disconnected islands (default: False, only keep largest connected component)."
    )
    parser.add_argument(
        "--plot-preview", "-p",
        action="store_true",
        help="Render and save high-resolution visual preview PNG"
    )

    args = parser.parse_args()

    input_file = args.input
    if not input_file:
        if DEFAULT_INPUT.exists():
            input_file = DEFAULT_INPUT
        elif FALLBACK_INPUT.exists():
            input_file = FALLBACK_INPUT
        else:
            print(f"[!] No input PBF found. Neither '{DEFAULT_INPUT}' nor '{FALLBACK_INPUT}' exists.")
            sys.exit(1)

    if args.output:
        output_file = args.output
    else:
        DEFAULT_OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
        output_file = (
            DEFAULT_OUTPUT_DIR
            / f"wroclaw_contracted_{args.skeleton_level}_{args.minor_level}.json"
        )

    preview_file = (
        DEFAULT_PREVIEW_DIR
        / f"wroclaw_contracted_{args.skeleton_level}_{args.minor_level}_preview.png"
    )

    max_rank = ROAD_HIERARCHY_LEVELS[args.minor_level]["rank"]
    nodes, ways, traffic_signals, traffic_signal_directions = load_network_from_pbf(input_file, max_rank=max_rank)

    simplified = contract_network_planar_faces(
        nodes=nodes,
        ways=ways,
        skeleton_cutoff=args.skeleton_level,
        minor_cutoff=args.minor_level,
        cluster_radius_m=args.cluster_radius,
        entry_cluster_radius_m=args.entry_cluster_radius,
        max_entry_border_dist_m=args.max_entry_border_dist,
        filter_lcc=(not args.keep_all_components),
        traffic_signals=traffic_signals,
        traffic_signal_directions=traffic_signal_directions,
    )

    print(f"[*] Saving contracted graph -> {output_file}...")
    output_file.parent.mkdir(parents=True, exist_ok=True)
    with open(output_file, "w", encoding="utf-8") as f:
        json.dump(simplified, f, indent=2)
    print(f"[+] Saved contracted graph ({output_file.stat().st_size / (1024 * 1024):.2f} MB)")

    if args.plot_preview:
        plot_contracted_preview(simplified, preview_file)

    print("\n[OK] Planar network contraction completed successfully.")


if __name__ == "__main__":
    main()
