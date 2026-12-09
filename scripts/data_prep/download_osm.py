#!/usr/bin/env python3
"""
scripts/data_prep/download_osm.py

Automates downloading raw OpenStreetMap data for Wrocław (Dolnośląskie, Poland)
with configurable road hierarchy cutoff filtering.

Workflow:
1. Downloads the regional extract from Geofabrik (dolnoslaskie-latest.osm.pbf).
2. Uses `osmium-tool` to extract the Wrocław bounding box (wroclaw.osm.pbf).
3. Filters road network using the requested cutoff level (e.g., motorway, primary, residential).
"""

import os
import sys
import shutil
import argparse
import subprocess
import urllib.request
from pathlib import Path
from tqdm import tqdm

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from scripts.utils.road_hierarchy import (
    CUTOFF_CHOICES,
    ROAD_HIERARCHY_LEVELS,
    get_osmium_filter_expressions,
    print_hierarchy_guide,
)

GEOFABRIK_DOLNOSLASKIE_URL = (
    "https://download.geofabrik.de/europe/poland/dolnoslaskie-latest.osm.pbf"
)

# Wrocław Bounding Box (min_lon, min_lat, max_lon, max_lat)
WROCLAW_BBOX = "16.80,51.02,17.22,51.21"
RAW_DATA_DIR = PROJECT_ROOT / "data" / "raw"


class DownloadProgressBar(tqdm):
    def update_to(self, b=1, bsize=1, tsize=None):
        if tsize is not None:
            self.total = tsize
        self.update(b * bsize - self.n)


def download_file(url: str, output_path: Path):
    output_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"[*] Downloading {url} -> {output_path}...")
    with DownloadProgressBar(unit="B", unit_scale=True, miniters=1, desc=output_path.name) as t:
        urllib.request.urlretrieve(url, filename=output_path, reporthook=t.update_to)
    print(f"[+] Download complete: {output_path} ({output_path.stat().st_size / (1024 * 1024):.2f} MB)")


def extract_wroclaw_with_osmium(source_pbf: Path, target_pbf: Path, bbox: str):
    osmium_bin = shutil.which("osmium")
    if not osmium_bin:
        print("[!] Warning: `osmium` CLI tool not found in PATH.")
        print("    On Linux/Ubuntu install it via: `sudo apt install osmium-tool`")
        print(f"    You can still use {source_pbf} directly or install osmium.")
        return False

    print(f"[*] Extracting bbox {bbox} using osmium...")
    cmd = [
        osmium_bin,
        "extract",
        "--bbox",
        bbox,
        "--set-bounds",
        str(source_pbf),
        "-o",
        str(target_pbf),
        "--overwrite",
    ]
    subprocess.run(cmd, check=True)
    print(f"[+] Extracted Wrocław PBF: {target_pbf} ({target_pbf.stat().st_size / (1024 * 1024):.2f} MB)")
    return True


def filter_vehicular_network(source_pbf: Path, target_pbf: Path, cutoff: str = "residential"):
    osmium_bin = shutil.which("osmium")
    if not osmium_bin:
        print("[!] Warning: `osmium` CLI tool not found. Skipping tags filtering.")
        return False

    filter_exprs = get_osmium_filter_expressions(cutoff)
    level_desc = ROAD_HIERARCHY_LEVELS[cutoff]["name_pl"]
    print(f"[*] Filtering road network with cutoff '{cutoff}' ({level_desc})...")
    print(f"    Filter expressions: {' '.join(filter_exprs)}")

    cmd = [
        osmium_bin,
        "tags-filter",
        str(source_pbf),
        *filter_exprs,
        "-o",
        str(target_pbf),
        "--overwrite",
    ]
    subprocess.run(cmd, check=True)
    print(f"[+] Filtered network saved to: {target_pbf} ({target_pbf.stat().st_size / (1024 * 1024):.2f} MB)")
    return True


def main():
    parser = argparse.ArgumentParser(
        description="Download and filter OpenStreetMap data for Wrocław."
    )
    parser.add_argument(
        "--cutoff", "-c",
        choices=CUTOFF_CHOICES,
        default="residential",
        help="Road hierarchy cutoff level (default: residential). Includes this level and all higher levels."
    )
    parser.add_argument(
        "--output-name",
        type=str,
        default=None,
        help="Custom output filename in data/raw/ (defaults to wroclaw_roads.osm.pbf or wroclaw_roads_{cutoff}.osm.pbf)"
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

    RAW_DATA_DIR.mkdir(parents=True, exist_ok=True)
    region_pbf = RAW_DATA_DIR / "dolnoslaskie-latest.osm.pbf"
    wroclaw_pbf = RAW_DATA_DIR / "wroclaw.osm.pbf"

    # Default output naming:
    if args.output_name:
        wroclaw_roads_pbf = RAW_DATA_DIR / args.output_name
    elif args.cutoff == "residential":
        wroclaw_roads_pbf = RAW_DATA_DIR / "wroclaw_roads.osm.pbf"
    else:
        wroclaw_roads_pbf = RAW_DATA_DIR / f"wroclaw_roads_{args.cutoff}.osm.pbf"

    # Step 1: Download regional extract if not already cached
    if not region_pbf.exists():
        download_file(GEOFABRIK_DOLNOSLASKIE_URL, region_pbf)
    else:
        print(f"[+] Cached regional PBF found: {region_pbf}")

    # Step 2: Extract Wrocław bounding box if not present
    if not wroclaw_pbf.exists():
        extracted = extract_wroclaw_with_osmium(region_pbf, wroclaw_pbf, WROCLAW_BBOX)
    else:
        print(f"[+] Cached Wrocław PBF found: {wroclaw_pbf}")
        extracted = True

    # Step 3: Filter vehicular network with requested cutoff
    if extracted:
        filter_vehicular_network(wroclaw_pbf, wroclaw_roads_pbf, cutoff=args.cutoff)

    print("\n[OK] Raw data preparation complete.")


if __name__ == "__main__":
    main()
