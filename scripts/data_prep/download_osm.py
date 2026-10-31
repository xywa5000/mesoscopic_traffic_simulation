#!/usr/bin/env python3
"""
scripts/data_prep/download_osm.py

Automates downloading raw OpenStreetMap data for Wrocław (Dolnośląskie, Poland).
Workflow:
1. Downloads the regional extract from Geofabrik (dolnoslaskie-latest.osm.pbf).
2. Uses `osmium-tool` (if available on Linux) to extract the Wrocław bounding box
   (including bypass AOW A8, A4 interchanges, and entry corridors).
3. Optionally filters out pedestrian/cycle tags to leave vehicular road network.
"""

import os
import sys
import shutil
import subprocess
import urllib.request
from pathlib import Path
from tqdm import tqdm

GEOFABRIK_DOLNOSLASKIE_URL = (
    "https://download.geofabrik.de/europe/poland/dolnoslaskie-latest.osm.pbf"
)

# Wrocław Bounding Box (min_lon, min_lat, max_lon, max_lat)
# Covers the municipality, AOW (A8), A4 junction at Bielany, and suburban fringes
WROCLAW_BBOX = "16.80,51.02,17.18,51.21"

PROJECT_ROOT = Path(__file__).resolve().parents[2]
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


def filter_vehicular_network(source_pbf: Path, target_pbf: Path):
    osmium_bin = shutil.which("osmium")
    if not osmium_bin:
        return False

    print("[*] Filtering vehicular road network (dropping non-drivable ways)...")
    filter_expr = (
        "w/highway=motorway,motorway_link,trunk,trunk_link,primary,primary_link,"
        "secondary,secondary_link,tertiary,tertiary_link,residential,living_street,unclassified"
    )
    cmd = [
        osmium_bin,
        "tags-filter",
        str(source_pbf),
        filter_expr,
        "-o",
        str(target_pbf),
        "--overwrite",
    ]
    subprocess.run(cmd, check=True)
    print(f"[+] Filtered vehicular network: {target_pbf} ({target_pbf.stat().st_size / (1024 * 1024):.2f} MB)")
    return True


def main():
    RAW_DATA_DIR.mkdir(parents=True, exist_ok=True)
    region_pbf = RAW_DATA_DIR / "dolnoslaskie-latest.osm.pbf"
    wroclaw_pbf = RAW_DATA_DIR / "wroclaw.osm.pbf"
    wroclaw_roads_pbf = RAW_DATA_DIR / "wroclaw_roads.osm.pbf"

    # Step 1: Download regional extract if not already cached
    if not region_pbf.exists():
        download_file(GEOFABRIK_DOLNOSLASKIE_URL, region_pbf)
    else:
        print(f"[+] Cached regional PBF found: {region_pbf}")

    # Step 2: Extract Wrocław bounding box
    extracted = extract_wroclaw_with_osmium(region_pbf, wroclaw_pbf, WROCLAW_BBOX)

    # Step 3: Filter vehicular network for simulation
    if extracted:
        filter_vehicular_network(wroclaw_pbf, wroclaw_roads_pbf)

    print("\n[OK] Raw data preparation complete.")


if __name__ == "__main__":
    main()
