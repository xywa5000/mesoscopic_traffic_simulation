#!/usr/bin/env python3
"""
scripts/data_prep/check_map.py

Visualizes the extracted/filtered OSM road network from a .osm.pbf file,
with support for cutoff filtering (e.g. up to motorway, primary, secondary, residential).

Usage:
    # Full preview of whatever is in the file:
    python scripts/data_prep/check_map.py

    # Filter on the fly down to primary arterials:
    python scripts/data_prep/check_map.py --cutoff primary

    # Filter down to secondary roads and show interactive window:
    python scripts/data_prep/check_map.py --cutoff secondary --show

    # List all available cutoff levels and descriptions:
    python scripts/data_prep/check_map.py --list-cutoffs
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
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.utils.road_hierarchy import (
    CUTOFF_CHOICES,
    ROAD_HIERARCHY_LEVELS,
    get_allowed_highway_tags,
    print_hierarchy_guide,
)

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
    "secondary": {"color": "#48cae4", "linewidth": 1.1, "zorder": 2, "label": "Secondary (Zbiorcze)"},
    "secondary_link": {"color": "#48cae4", "linewidth": 0.8, "zorder": 2, "label": "Secondary link"},
    "tertiary": {"color": "#0077b6", "linewidth": 0.8, "zorder": 2, "label": "Tertiary (Lokalne kluczowe)"},
    "tertiary_link": {"color": "#0077b6", "linewidth": 0.6, "zorder": 2, "label": "Tertiary link"},
    "residential": {"color": "#6c757d", "linewidth": 0.4, "zorder": 1, "label": "Residential"},
    "living_street": {"color": "#5c677d", "linewidth": 0.4, "zorder": 1, "label": "Living street"},
    "unclassified": {"color": "#495057", "linewidth": 0.4, "zorder": 1, "label": "Unclassified"},
    "service": {"color": "#343a40", "linewidth": 0.3, "zorder": 1, "label": "Service / dojazdy"},
    "other": {"color": "#2b2d42", "linewidth": 0.3, "zorder": 1, "label": "Other roads"},
}


def load_roads_via_pyosmium(pbf_path: Path):
    """Extract road line strings and highway tags using osmium (pyosmium)."""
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
    print(f"[*] Parsing PBF using python-osmium: {pbf_path}...")
    handler.apply_file(str(pbf_path), locations=True, idx="flex_mem")
    return handler.roads


def load_roads_via_osmium_tool(pbf_path: Path):
    """Fallback: convert PBF to GeoJSON using CLI `osmium export` and parse."""
    osmium_bin = shutil.which("osmium")
    if not osmium_bin:
        raise RuntimeError(
            "Neither `osmium` Python package nor `osmium` CLI is installed. "
            "Install one of them via: `pip install osmium` or `sudo apt install osmium-tool`"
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
        print("[i] `osmium` Python library not found. Falling back to system `osmium` CLI...")
        return load_roads_via_osmium_tool(pbf_path)


def filter_roads_by_cutoff(roads, cutoff: str):
    """Filter roads list to only include types up to the cutoff level."""
    allowed_tags = get_allowed_highway_tags(cutoff)
    filtered = [(hw, coords) for hw, coords in roads if hw in allowed_tags]
    return filtered


def plot_road_network(roads, total_loaded: int, output_path: Path, cutoff: str = None, show: bool = False):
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

    fig, ax = plt.subplots(figsize=(14, 14), facecolor="#141414")
    ax.set_facecolor("#141414")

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
            alpha=0.9
        )
        ax.add_collection(lc)

        # Add to legend if significant
        if cat in ["motorway", "trunk", "primary", "secondary", "tertiary", "residential", "service"]:
            label_text = f"{style['label']} ({type_counts[cat]:,})"
            legend_elements.append(
                Line2D([0], [0], color=style["color"], lw=max(1.5, style["linewidth"]), label=label_text)
            )

    ax.autoscale()
    ax.set_aspect("equal", adjustable="datalim")

    # Titles & styling
    cutoff_suffix = f" [Cutoff: {cutoff.upper()}]" if cutoff else " [Full Network]"
    ax.set_title(
        f"Wrocław Road Network - Mesoscopic Simulation Preview{cutoff_suffix}\n"
        f"Displayed segments: {len(roads):,} / {total_loaded:,} ({len(roads) / total_loaded * 100:.1f}%)",
        color="white",
        fontsize=15,
        pad=15,
        fontweight="bold"
    )
    ax.tick_params(colors="gray", labelsize=9)
    for spine in ax.spines.values():
        spine.set_color("#2a2a2a")

    ax.grid(True, color="#222222", linestyle="--", linewidth=0.5, alpha=0.5)
    ax.set_xlabel("Longitude (°E)", color="gray", fontsize=10)
    ax.set_ylabel("Latitude (°N)", color="gray", fontsize=10)

    if legend_elements:
        ax.legend(
            handles=legend_elements,
            loc="upper left",
            facecolor="#1e1e1e",
            edgecolor="#3a3a3a",
            labelcolor="white",
            fontsize=9,
            framealpha=0.92
        )

    output_path.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(output_path, dpi=300, facecolor=fig.get_facecolor(), edgecolor="none")
    print(f"[+] Saved preview image to: {output_path}")

    # Print summary statistics
    print("\n--- Rozkład hierarchii drogowej (Road Breakdown) ---")
    for cat, count in type_counts.most_common():
        pct = (count / len(roads)) * 100
        print(f"  {cat:<18}: {count:>7,} ({pct:>5.1f}%)")
    print("----------------------------------------------------\n")

    if show:
        try:
            plt.show()
        except Exception as e:
            print(f"[!] Could not open GUI window: {e}")


def main():
    parser = argparse.ArgumentParser(
        description="Visualize extracted OSM road network with optional cutoff filtering."
    )
    parser.add_argument(
        "--input", "-i",
        type=Path,
        default=None,
        help="Path to .osm.pbf file (defaults to data/raw/wroclaw_roads.osm.pbf or wroclaw.osm.pbf)"
    )
    parser.add_argument(
        "--output", "-o",
        type=Path,
        default=None,
        help="Path to output PNG image (defaults to data/outputs/wroclaw_network_preview[_cutoff].png)"
    )
    parser.add_argument(
        "--cutoff", "-c",
        choices=CUTOFF_CHOICES,
        default=None,
        help="Filter roads up to this hierarchy cutoff (e.g. motorway, trunk, primary, secondary, tertiary, residential)"
    )
    parser.add_argument(
        "--show", "-s",
        action="store_true",
        help="Open interactive GUI window"
    )
    parser.add_argument(
        "--list-cutoffs",
        action="store_true",
        help="Print detailed information about available cutoff levels and exit."
    )

    args = parser.parse_args()

    if args.list_cutoffs:
        print_hierarchy_guide()
        sys.exit(0)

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

    # Determine output file
    if args.output:
        output_file = args.output
    elif args.cutoff:
        output_file = PROJECT_ROOT / "data" / "outputs" / f"wroclaw_network_{args.cutoff}.png"
    else:
        output_file = DEFAULT_OUTPUT

    print(f"[*] Input file: {input_file}")
    roads = get_roads_data(input_file)
    total_loaded = len(roads)

    if not roads:
        print("[!] No road segments extracted from file.")
        sys.exit(1)

    # Apply cutoff if specified
    if args.cutoff:
        desc = ROAD_HIERARCHY_LEVELS[args.cutoff]["name_pl"]
        print(f"[*] Applying cutoff '{args.cutoff}': {desc}")
        roads = filter_roads_by_cutoff(roads, args.cutoff)
        print(f"[*] Filtered: {len(roads):,} of {total_loaded:,} segments retained ({len(roads) / total_loaded * 100:.1f}%)")
        if not roads:
            print(f"[!] No segments matched cutoff '{args.cutoff}'. Check input file contents.")
            sys.exit(1)

    plot_road_network(roads, total_loaded, output_file, cutoff=args.cutoff, show=args.show)


if __name__ == "__main__":
    main()
