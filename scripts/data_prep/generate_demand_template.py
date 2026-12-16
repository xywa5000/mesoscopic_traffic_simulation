#!/usr/bin/env python3
"""
scripts/data_prep/generate_demand_template.py

Generates an editable traffic generation (demand) template file (JSON or YAML)
listing all traffic source nodes in the contracted network:
1. External entry corridors (wjazdy zewnętrzne do aglomeracji / tranzyt).
2. Internal residential centroids (super-węzły osiedlowe / źródła wewnętrzne).

Each entry contains human-readable identifiers:
- Geographic compass direction & distance from Wrocław Rynek (City Center).
- Municipal sector / district estimation (Krzyki, Fabryczna, Psie Pole, etc.).
- Bounding streets and arterial road names.
- Size indicators (internal street length in km, number of local alleys).
- A clean, dedicated field `vehicles_per_hour` (or flow rate) for manual input.

Usage:
    # Generate empty template with zeros for manual filling (JSON):
    python scripts/data_prep/generate_demand_template.py

    # Generate template in YAML format (easy to edit by hand with comments):
    python scripts/data_prep/generate_demand_template.py --format yaml

    # Pre-fill with realistic baseline heuristic values (can still be edited):
    python scripts/data_prep/generate_demand_template.py --preset-heuristic --format yaml

    # Pre-fill with morning peak heuristic (strong center attraction, low external exit weight):
    python scripts/data_prep/generate_demand_template.py --preset-morning-peak --format yaml
"""

import os
import sys
import math
import json
import argparse
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

SIMULATION_NETWORK_JSON = (
    PROJECT_ROOT / "data" / "processed" / "wroclaw_simulation_network.json"
)
CONTRACTED_NETWORK_JSON = (
    PROJECT_ROOT / "data" / "processed" / "wroclaw_contracted_tertiary_residential.json"
)
DEFAULT_NETWORK_JSON = (
    SIMULATION_NETWORK_JSON if SIMULATION_NETWORK_JSON.exists() else CONTRACTED_NETWORK_JSON
)
DEFAULT_OUTPUT_JSON = (
    PROJECT_ROOT / "data" / "processed" / "traffic_generation_template.json"
)
DEFAULT_OUTPUT_YAML = (
    PROJECT_ROOT / "data" / "processed" / "traffic_generation_template.yaml"
)

# Coordinates of Wrocław City Center (Rynek / Town Hall)
WROCLAW_RYNEK_LON = 17.0320
WROCLAW_RYNEK_LAT = 51.1098


def haversine_km(lon1: float, lat1: float, lon2: float, lat2: float) -> float:
    """Distance in kilometers between two coordinates."""
    r = 6371.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dl / 2.0) ** 2
    return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def get_compass_and_sector(lon: float, lat: float):
    """
    Computes compass direction and estimated Wrocław district sector relative to City Center.
    """
    dist_km = haversine_km(WROCLAW_RYNEK_LON, WROCLAW_RYNEK_LAT, lon, lat)
    d_lat = lat - WROCLAW_RYNEK_LAT
    d_lon = (lon - WROCLAW_RYNEK_LON) * math.cos(math.radians(WROCLAW_RYNEK_LAT))

    angle = math.degrees(math.atan2(d_lon, d_lat)) % 360  # 0=N, 90=E, 180=S, 270=W

    if 337.5 <= angle or angle < 22.5:
        direction = "N (Północ)"
        district = "Psie Pole / Karłowice / Poświętne"
    elif 22.5 <= angle < 67.5:
        direction = "NE (Północny Wschód)"
        district = "Psie Pole / Zakrzów / Kowale / Swojczyce"
    elif 67.5 <= angle < 112.5:
        direction = "E (Wschód)"
        district = "Śródmieście / Biskupin / Sępolno / Wojnów"
    elif 112.5 <= angle < 157.5:
        direction = "SE (Południowy Wschód)"
        district = "Krzyki / Gaj / Tarnogaj / Jagodno / Brochów"
    elif 157.5 <= angle < 202.5:
        direction = "S (Południe)"
        district = "Krzyki / Borek / Partynice / Ołtaszyn"
    elif 202.5 <= angle < 247.5:
        direction = "SW (Południowy Zachód)"
        district = "Fabryczna / Grabiszyn / Oporów / Klecina"
    elif 247.5 <= angle < 292.5:
        direction = "W (Zachód)"
        district = "Fabryczna / Muchobór / Nowy Dwór / Żerniki"
    else:
        direction = "NW (Północny Zachód)"
        district = "Fabryczna / Leśnica / Pilczyce / Kozanów"

    if dist_km < 2.0:
        district = "Centrum / Stare Miasto / Śródmieście / Nadodrze"

    return direction, district, round(dist_km, 1)


def build_traffic_generation_template(
    network_data: dict,
    preset_heuristic: bool = False,
    preset_morning_peak: bool = False,
    absorption_ratio: float = 1.0,
) -> dict:
    """
    Builds structured traffic generation and absorption dictionary for all sources/targets.
    """
    ext_entries = network_data.get("external_entries", [])
    centroids = network_data.get("centroids", [])

    # Map of short_id / map_id -> simulation node id (if simulation network nodes are present)
    sim_node_lookup = {
        n.get("map_id"): n["id"]
        for n in network_data.get("nodes", [])
        if n.get("map_id")
    }

    sources_ext = []
    for idx, e in enumerate(ext_entries):
        lon, lat = e["lon"], e["lat"]
        direction, district, dist_km = get_compass_and_sector(lon, lat)

        hw = e.get("highway", "arterial")
        name = e.get("name")
        ref = e.get("ref")

        # Human label construction
        label_parts = []
        if ref:
            label_parts.append(f"[{ref}]")
        if name:
            label_parts.append(name)
        elif hw == "motorway":
            label_parts.append("Korytarz Autostradowy / Ekspresowy")
        else:
            label_parts.append(f"Wlot {hw.upper()}")

        label_str = " ".join(label_parts) + f" — {direction} ({dist_km} km od centrum)"

        # Heuristic baseline estimate (if requested)
        if preset_heuristic or preset_morning_peak:
            rate_map = {
                "motorway": 1600.0,
                "trunk": 1200.0,
                "primary": 850.0,
                "secondary": 450.0,
                "tertiary": 250.0,
            }
            default_rate = rate_map.get(hw, 350.0)
        else:
            default_rate = 0.0

        map_id = e.get("short_id", f"E{idx + 1}")
        sim_node_id = sim_node_lookup.get(map_id, f"ENTRY_{map_id}")
        if preset_morning_peak:
            # In morning peak external corridors mainly feed inbound traffic into the city
            target_weight = round(default_rate * 0.15, 1)
            absorption_rate = target_weight
        elif preset_heuristic:
            absorption_rate = round(default_rate * absorption_ratio, 1)
            target_weight = absorption_rate
        else:
            absorption_rate = 0.0
            target_weight = 0.0
        sources_ext.append({
            "id": e["id"],
            "map_id": map_id,
            "sim_node_id": sim_node_id,
            "category": "external_entry_corridor",
            "label": f"[{map_id}] " + label_str,
            "highway_type": hw,
            "road_name": name,
            "road_ref": ref,
            "direction": direction,
            "sector": district,
            "distance_from_rynek_km": dist_km,
            "coordinates": {"lon": round(lon, 5), "lat": round(lat, 5)},
            "input_vehicles_per_hour": default_rate,
            "absorption_vehicles_per_hour": absorption_rate,
            "target_weight": target_weight,
        })

    sources_centroids = []
    for idx, c in enumerate(centroids):
        lon, lat = c["lon"], c["lat"]
        direction, district, dist_km = get_compass_and_sector(lon, lat)

        road_len_m = c.get("internal_road_length_m", 0.0)
        road_len_km = round(road_len_m / 1000.0, 2)
        ways_count = c.get("internal_ways_count", 0)
        gw_count = c.get("gateway_count", len(c.get("gateway_node_ids", [])))

        bounding_streets = c.get("bounding_streets", [])
        if bounding_streets:
            streets_str = ", ".join(bounding_streets[:3])
            if len(bounding_streets) > 3:
                streets_str += f" (+{len(bounding_streets) - 3} innych)"
            label_str = f"Kwartał: {streets_str} — {district} [{direction}]"
        else:
            label_str = f"Kwartał osiedlowy — {district} [{direction}, {dist_km} km]"

        if preset_morning_peak:
            base_rate = max(30.0, road_len_km * 25.0)
            if dist_km <= 3.0:
                # City center: low morning outbound generation, high workplace/service attraction
                default_rate = round(max(15.0, base_rate * 0.4), 0)
                target_weight = round(base_rate * 4.0, 1)
            elif dist_km <= 6.0:
                # Inner ring: balanced-to-elevated attraction
                default_rate = round(max(25.0, base_rate * 0.9), 0)
                target_weight = round(base_rate * 1.6, 1)
            else:
                # Outer residential neighborhoods: strong outbound commuter generation
                default_rate = round(max(35.0, base_rate * 1.15), 0)
                target_weight = round(base_rate * 0.5, 1)
            absorption_rate = target_weight
        elif preset_heuristic:
            # Approx 25 vehicles per hour per km of residential street grid (morning outbound peak)
            default_rate = round(max(30.0, road_len_km * 25.0), 0)
            absorption_rate = round(default_rate * absorption_ratio, 1)
            target_weight = absorption_rate
        else:
            default_rate = 0.0
            absorption_rate = 0.0
            target_weight = 0.0

        map_id = c.get("short_id", f"C{idx + 1}")
        sim_node_id = sim_node_lookup.get(map_id, f"CENTROID_{map_id}")
        sources_centroids.append({
            "id": c["id"],
            "map_id": map_id,
            "sim_node_id": sim_node_id,
            "category": "internal_residential_centroid",
            "label": f"[{map_id}] " + label_str,
            "district": district,
            "direction": direction,
            "distance_from_rynek_km": dist_km,
            "bounding_streets": bounding_streets,
            "internal_road_length_km": road_len_km,
            "internal_ways_count": ways_count,
            "outlets_gateway_count": gw_count,
            "coordinates": {"lon": round(lon, 5), "lat": round(lat, 5)},
            "input_vehicles_per_hour": default_rate,
            "absorption_vehicles_per_hour": absorption_rate,
            "target_weight": target_weight,
        })

    template = {
        "_description": (
            "Konfiguracja natężenia generacji i absorpcji ruchu dla mezoskopowej symulacji Wrocławia. "
            "Pola: 'input_vehicles_per_hour' (generacja), 'absorption_vehicles_per_hour' (absorpcja) "
            "oraz 'target_weight' (waga atrakcyjności celu dla modelu grawitacyjnego/ważonego)."
        ),
        "metadata": {
            "city": "Wrocław",
            "units": "vehicles_per_hour",
            "absorption_ratio": absorption_ratio,
            "total_external_entries": len(sources_ext),
            "total_internal_centroids": len(sources_centroids),
            "total_traffic_sources": len(sources_ext) + len(sources_centroids),
        },
        "external_entries": sources_ext,
        "internal_centroids": sources_centroids,
    }

    return template


def main():
    parser = argparse.ArgumentParser(
        description="Generate human-readable traffic demand input template for simulation sources."
    )
    parser.add_argument(
        "--input", "-i",
        type=Path,
        default=DEFAULT_NETWORK_JSON,
        help="Input contracted network JSON (defaults to data/processed/wroclaw_contracted_tertiary_residential.json)"
    )
    parser.add_argument(
        "--output", "-o",
        type=Path,
        default=None,
        help="Output template file path (defaults to data/processed/traffic_generation_template.[json|yaml])"
    )
    parser.add_argument(
        "--format", "-f",
        choices=["json", "yaml"],
        default="json",
        help="Output format: 'json' or 'yaml' (YAML is especially readable for manual editing). Default: json."
    )
    parser.add_argument(
        "--preset-heuristic",
        action="store_true",
        help="Pre-fill placeholder values using network hierarchy and residential street length heuristic."
    )
    parser.add_argument(
        "--preset-morning-peak",
        action="store_true",
        help="Pre-fill values tuned for morning peak (strong center attraction, outbound suburbs, low external exit weights)."
    )
    parser.add_argument(
        "--absorption-ratio",
        type=float,
        default=1.0,
        help="Proportionality factor for absorption relative to generation when --preset-heuristic is set (default: 1.0)."
    )

    args = parser.parse_args()

    if not args.input.exists():
        print(f"[!] Error: Input file '{args.input}' does not exist.")
        print("    Please run `python scripts/data_prep/contract_network.py` first.")
        sys.exit(1)

    print(f"[*] Reading contracted network from: {args.input}...")
    with open(args.input, "r", encoding="utf-8") as f:
        network_data = json.load(f)

    template = build_traffic_generation_template(
        network_data,
        preset_heuristic=args.preset_heuristic,
        preset_morning_peak=args.preset_morning_peak,
        absorption_ratio=args.absorption_ratio,
    )

    # Determine default output
    if args.output:
        out_path = args.output
    else:
        out_path = DEFAULT_OUTPUT_YAML if args.format == "yaml" else DEFAULT_OUTPUT_JSON

    out_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"[*] Exporting demand template ({args.format.upper()}) -> {out_path}...")

    if args.format == "yaml":
        try:
            import yaml
            with open(out_path, "w", encoding="utf-8") as f:
                yaml.dump(template, f, allow_unicode=True, sort_keys=False, indent=2)
        except ImportError:
            print("[!] Warning: PyYAML not found. Falling back to JSON format.")
            out_path = out_path.with_suffix(".json")
            with open(out_path, "w", encoding="utf-8") as f:
                json.dump(template, f, indent=2, ensure_ascii=False)
    else:
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(template, f, indent=2, ensure_ascii=False)

    meta = template["metadata"]
    print(f"\n[OK] Template generated successfully:")
    print(f"     - External Corridors (Wloty z zewnątrz): {meta['total_external_entries']}")
    print(f"     - Internal Centroids (Kwartały osiedli): {meta['total_internal_centroids']}")
    print(f"     - Plik gotowy do ręcznego wpisywania wartości: {out_path}")


if __name__ == "__main__":
    main()
