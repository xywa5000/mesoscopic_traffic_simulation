#!/usr/bin/env python3
"""
scripts/data_prep/check_map.py

Visualizes the extracted/filtered OSM road network from a .osm.pbf file.
Works seamlessly on Linux (headless or desktop) and Windows:
- Extracts road geometry and highway types.
- Groups and color-codes roads by functional hierarchy (motorways, primary, secondary, etc.).
- Computes summary statistics (segment counts, hierarchy distribution).
- Generates a high-resolution map image: `data/outputs/wroclaw_network_preview.png`.
- Displays an interactive window if GUI is supported / requested.

Usage:
    python scripts/data_prep/check_map.py
    python scripts/data_prep/check_map.py --input data/raw/wroclaw_roads.osm.pbf --output data/outputs/my_map.png --show
"""

import os
import sys
import argparse
import shutil
import subprocess
import json
import tempfile
from pathlib import Path
from collections import Counter

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_INPUT = PROJECT_ROOT / "data" / "raw" / "wroclaw_roads.osm.pbf"
FALLBACK_INPUT = PROJECT_ROOT / "data" / "raw" / "wroclaw.osm.pbf"
DEFAULT_OUTPUT = PROJECT_ROOT / "data" / "outputs" / "wroclaw_network_preview.png"

# Color and line width styling for road hierarchy
ROAD_STYLES = {
    "motorway": {"color": "#e63946", "linewidth": 2.2, "zorder": 5, "label": "Motorway / AOW"},
    "motorway_link": {"color": "#e63946", "linewidth": 1.4, "zorder": 5, "label": "Motorway link"},
    "trunk": {"color": "#f77f00", "linewidth": 1.8, "zorder": 4, "label": "Trunk (Drogi krajowe)"},
    "trunk_link": {"color": "#f77f00", "linewidth": 1.2, "zorder": 4, "label": "Trunk link"},
    "primary": {"color": "#fcbf49", "linewidth": 1.5, "zorder": 3, "label": "Primary (Główne arterie)"},
    "primary_link": {"color": "#fcbf49", "linewidth": 1.0, "zorder": 3, "label": "Primary link"},
    "secondary": {"color": "#48cae4", "linewidth": 1.1, "zorder": 2, "label": "Secondary"},
    "tertiary": {"color": "#0077b6", "linewidth": 0.8, "zorder": 2, "label": "Tertiary"},
    "residential": {"color": "#4a4e69", "linewidth": 0.4, "zorder": 1, "label": "Residential"},
    "living_street": {"color": "#6c757d", "linewidth": 0.4, "zorder": 1, "label": "Living street"},
    "unclassified": {"color": "#adb5bd", "linewidth": 0.5, "zorder": 1, "label": "Unclassified"},
    "other": {"color": "#343a40", "linewidth": 0.3, "zorder": 1, "label": "Other roads"},
}


def load_roads_via_pyosmium(pbf_path: Path):
    """Extract road line strings and highway tags using pyosmium."""
    import osmium

    class RoadHandler(osmium.SimpleHandler):
        def __init__(self):
            super().__init__()
            self.roads = []

        def way(self, w):
            if "highway" in w.tags:
                hw = w.tags["highway"]
                try:
                    coords = [(n.lon, n.lat) for n in w.nodes]
                    if len(coords) >= 2:
                        self.roads.append((hw, coords))
                except osmium.InvalidLocationError:
                    pass

    handler = RoadHandler()
    print(f"[*] Parsing PBF using pyosmium: {pbf_path}...")
    handler.apply_file(str(pbf_path), locations=True, idx="flex_mem")
    return handler.roads


def load_roads_via_osmium_tool(pbf_path: Path):
    """Fallback: convert PBF to GeoJSON using CLI `osmium export` and parse."""
    osmium_bin = shutil.which("osmium")
    if not osmium_bin:
        raise RuntimeError(
            "Neither `pyosmium` nor `osmium` CLI is installed. "
            "Install one of them via: `pip install pyosmium` or `sudo apt install osmium-tool`"
        )

    with tempfile.NamedTemporaryFile(suffix=".geojson", delete=False) as tmp:
        tmp_geojson = Path(tmp.name)

    try:
        print(f"[*] Exporting PBF to GeoJSON using `osmium export`: {pbf_path}...")
        cmd = [
            osmium_bin,
            "export",
            str(pbf_path),
            "-o",
            str(tmp_geojson),
            "--geometry-types=linestring",
            "--overwrite",
        ]
        subprocess.run(cmd, check=True)

        print("[*] Reading generated GeoJSON...")
        with open(tmp_geojson, "r", encoding="utf-8") as f:
            data = json.load(f)

        roads = []
        for feature in data.get("features", []):
            geom = feature.get("geometry", {})
            props = feature.get("properties", {})
            hw = props.get("highway", "other")
            if geom.get("type") == "LineString":
                coords = geom.get("coordinates", [])
                if len(coords) >= 2:
                    roads.append((hw, coords))
        return roads
    finally:
        if tmp_geojson.exists():
            tmp_geojson.unlink()


def get_roads_data(pbf_path: Path):
    try:
        import osmium  # type: ignore # noqa: F401
        return load_roads_via_pyosmium(pbf_path)
    except ImportError:
        print("[i] `pyosmium` not installed in current environment. Using CLI fallback...")
        return load_roads_via_osmium_tool(pbf_path)


def plot_road_network(roads, output_path: Path, show: bool = False):
    import matplotlib
    if not show or not os.environ.get("DISPLAY"):
        matplotlib.use("Agg")  # Headless mode for servers/CI/Linux without X11
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    from matplotlib.lines import Line2D

    print(f"[*] Rendering {len(roads):,} road segments...")

    # Group roads by style categories
    grouped_segments = {}
    type_counts = Counter()

    for hw, coords in roads:
        category = hw if hw in ROAD_STYLES else "other"
        grouped_segments.setdefault(category, []).append(coords)
        type_counts[category] += 1

    fig, ax = plt.subplots(figsize=(14, 14), facecolor="#1a1a1a")
    ax.set_facecolor("#1a1a1a")

    legend_elements = []

    # Draw from lower to higher hierarchy
    sorted_categories = sorted(
        ROAD_STYLES.keys(),
        key=lambda k: ROAD_STYLES[k]["zorder"]
    )

    for cat in sorted_categories:
        segments = grouped_segments.get(cat, [])
        if not segments:
            continue
        style = ROAD_STYLES[cat]
        lc = LineCollection(
            segments,
            colors=style["color"],
            linewidths=style["linewidth"],
            zorder=style["zorder"],
            alpha=0.85
        )
        ax.add_collection(lc)

        # Add to legend if significant
        if cat in ["motorway", "trunk", "primary", "secondary", "tertiary", "residential"]:
            label_text = f"{style['label']} ({type_counts[cat]:,})"
            legend_elements.append(
                Line2D([0], [0], color=style["color"], lw=max(1.5, style["linewidth"]), label=label_text)
            )

    ax.autoscale()
    ax.set_aspect("equal", adjustable="datalim")

    # Titles & styling
    ax.set_title(
        f"Wrocław Road Network - Mesoscopic Simulation Preview\nTotal segments: {len(roads):,}",
        color="white",
        fontsize=16,
        pad=15,
        fontweight="bold"
    )
    ax.tick_params(colors="gray", labelsize=9)
    for spine in ax.spines.values():
        spine.set_color("#333333")

    ax.grid(True, color="#2a2a2a", linestyle="--", linewidth=0.5, alpha=0.5)
    ax.set_xlabel("Longitude (°E)", color="gray", fontsize=10)
    ax.set_ylabel("Latitude (°N)", color="gray", fontsize=10)

    leg = ax.legend(
        handles=legend_elements,
        loc="upper left",
        facecolor="#262626",
        edgecolor="#404040",
        labelcolor="white",
        fontsize=9,
        framealpha=0.9
    )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(output_path, dpi=300, facecolor=fig.get_facecolor(), edgecolor="none")
    print(f"[+] Saved preview image to: {output_path}")

    # Print summary statistics
    print("\n--- Road Hierarchy Breakdown ---")
    for cat, count in type_counts.most_common():
        pct = (count / len(roads)) * 100
        print(f"  {cat:<18}: {count:>7,} ({pct:>5.1f}%)")
    print("--------------------------------\n")

    if show:
        try:
            plt.show()
        except Exception as e:
            print(f"[!] Could not open GUI window: {e}")


def main():
    parser = argparse.ArgumentParser(description="Visualize extracted OSM road network.")
    parser.add_argument(
        "--input", "-i",
        type=Path,
        default=None,
        help="Path to .osm.pbf file (defaults to data/raw/wroclaw_roads.osm.pbf or wroclaw.osm.pbf)"
    )
    parser.add_argument(
        "--output", "-o",
        type=Path,
        default=DEFAULT_OUTPUT,
        help="Path to output PNG image (defaults to data/outputs/wroclaw_network_preview.png)"
    )
    parser.add_argument(
        "--show", "-s",
        action="store_true",
        help="Open interactive GUI window"
    )

    args = parser.parse_args()

    # Determine input file
    input_file = args.input
    if not input_file:
        if DEFAULT_INPUT.exists():
            input_file = DEFAULT_INPUT
        elif FALLBACK_INPUT.exists():
            input_file = FALLBACK_INPUT
        else:
            print(f"[!] No input PBF found. Neither '{DEFAULT_INPUT}' nor '{FALLBACK_INPUT}' exists.")
            print("    Please run `python scripts/data_prep/download_osm.py` first.")
            sys.exit(1)

    print(f"[*] Input file: {input_file}")
    roads = get_roads_data(input_file)

    if not roads:
        print("[!] No road segments extracted from file.")
        sys.exit(1)

    plot_road_network(roads, args.output, show=args.show)


if __name__ == "__main__":
    main()
