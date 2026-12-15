#!/usr/bin/env python3
"""
scripts/analysis/visualize_results.py

Step 3 of the simulation pipeline: analyzes simulation outputs and generates:
1. Percentage trip time elongation relative to theoretical time over time (whole network).
2. Time x Edge heatmap treating each road (Part A + Part B) as a single combined unit.
3. Animated color-coded congestion map over time (.gif / .mp4).

Usage:
    python scripts/analysis/visualize_results.py data/outputs/baseline_run
    python scripts/analysis/visualize_results.py data/outputs/base_02_four_way_intersection --network experiments/base_scenarios/02_four_way_intersection/network.json
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
from pathlib import Path
from typing import Optional

import matplotlib

matplotlib.use("Agg")
import matplotlib.colors as mcolors
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.collections import LineCollection
import numpy as np
import pandas as pd

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


def compute_edge_capacity(edge: dict, effective_vehicle_length_m: float = 7.0, min_lane_capacity: int = 1) -> int:
    """Computes total Part A + Part B capacity matching NetworkLoader.cpp."""
    def _part_cap(part: dict) -> int:
        length_m = float(part.get("length_m", 0.0))
        lanes = int(part.get("lanes_count", 1))
        per_lane = max(min_lane_capacity, math.floor(length_m / effective_vehicle_length_m))
        return per_lane * lanes

    return _part_cap(edge.get("part_a", {})) + _part_cap(edge.get("part_b", {}))


def infer_network_path(run_dir: Path, edge_ids: set[str]) -> Optional[Path]:
    """Best-effort auto-detection of the network JSON matching the output edge IDs."""
    candidates = [
        PROJECT_ROOT / "data" / "processed" / "wroclaw_simulation_network.json",
        *sorted((PROJECT_ROOT / "experiments" / "base_scenarios").glob("*/network.json")),
    ]
    best_path: Optional[Path] = None
    best_overlap = 0
    for cand in candidates:
        if not cand.exists():
            continue
        try:
            with cand.open("r", encoding="utf-8") as f:
                data = json.load(f)
            net_edges = {e["id"] for e in data.get("edges", [])}
            overlap = len(edge_ids & net_edges)
            if overlap > best_overlap:
                best_overlap = overlap
                best_path = cand
        except (OSError, json.JSONDecodeError, KeyError):
            continue
    return best_path if best_overlap > 0 else None


def load_network_metadata(network_path: Path) -> tuple[dict, pd.DataFrame]:
    """Loads raw network JSON and returns (raw_dict, edge_metadata_df)."""
    with network_path.open("r", encoding="utf-8") as f:
        net = json.load(f)

    node_coords = {
        n["id"]: n["coords"]
        for n in net.get("nodes", [])
        if isinstance(n.get("coords"), list) and len(n["coords"]) >= 2
    }

    rows = []
    for edge in net.get("edges", []):
        coords = edge.get("coords")
        if not coords or len(coords) < 2:
            u_pt = node_coords.get(edge.get("from_node"))
            v_pt = node_coords.get(edge.get("to_node"))
            coords = [u_pt, v_pt] if (u_pt is not None and v_pt is not None) else []

        rows.append(
            {
                "edge_id": edge["id"],
                "name": edge.get("name") or edge["id"],
                "highway": edge.get("highway") or "unknown",
                "total_length_m": float(edge.get("total_length_m", 0.0)),
                "speed_limit_kmh": float(edge.get("speed_limit_kmh", 50.0)),
                "capacity_ab": compute_edge_capacity(edge),
                "coords": coords,
            }
        )

    edge_df = pd.DataFrame(rows)
    return net, edge_df


def compute_elongation_series(
    events_df: pd.DataFrame,
    bucket_sec: float = 60.0,
) -> tuple[pd.DataFrame, dict[str, float]]:
    """
    Computes per-bucket percentage trip time elongation from ARRIVAL events
    and cumulative network occupancy from SPAWN/ARRIVAL events.
    """
    arrivals = events_df[events_df["event_type"] == "ARRIVAL"].copy()
    arrivals = arrivals[arrivals["t_theoretical"] > 0].copy()
    if arrivals.empty:
        return pd.DataFrame(), {}

    arrivals["elongation_pct"] = (
        (arrivals["t_real"] - arrivals["t_theoretical"]) / arrivals["t_theoretical"]
    ) * 100.0
    arrivals["bucket_start_sec"] = np.floor(arrivals["timestamp"] / bucket_sec) * bucket_sec

    grouped = arrivals.groupby("bucket_start_sec")["elongation_pct"].agg(
        count="count",
        mean="mean",
        median="median",
        p25=lambda s: np.percentile(s, 25),
        p75=lambda s: np.percentile(s, 75),
        p90=lambda s: np.percentile(s, 90),
    )

    max_t = float(events_df["timestamp"].max())
    all_buckets = np.arange(0.0, max_t + 1e-9, bucket_sec)
    series_df = grouped.reindex(all_buckets).reset_index()
    series_df = series_df.rename(columns={"index": "bucket_start_sec"})
    series_df["count"] = series_df["count"].fillna(0).astype(int)

    # Active vehicles in network at the end of each bucket
    spawns = events_df[events_df["event_type"] == "SPAWN"]["timestamp"].to_numpy()
    arr_t = arrivals["timestamp"].to_numpy()
    bucket_ends = series_df["bucket_start_sec"].to_numpy() + bucket_sec
    spawns_sorted = np.sort(spawns)
    arr_sorted = np.sort(arr_t)
    cum_spawned = np.searchsorted(spawns_sorted, bucket_ends, side="right")
    cum_arrived = np.searchsorted(arr_sorted, bucket_ends, side="right")
    series_df["in_network"] = np.maximum(0, cum_spawned - cum_arrived)

    overall = {
        "mean_elongation_pct": float(arrivals["elongation_pct"].mean()),
        "median_elongation_pct": float(arrivals["elongation_pct"].median()),
        "p90_elongation_pct": float(np.percentile(arrivals["elongation_pct"], 90)),
        "arrivals_count": int(len(arrivals)),
    }
    return series_df, overall


def load_combined_edge_timeseries(
    run_dir: Path,
    edge_meta_df: Optional[pd.DataFrame],
    bucket_sec: float = 60.0,
) -> tuple[pd.DataFrame, str]:
    """
    Loads edge-level time series treating Part A + Part B as a single road unit.
    Prefers `edge_snapshots.csv` if present; otherwise falls back to `edge_metrics.csv`.
    Returns (df_with_time_sec_edge_id_occ_ab_occ_pct, source_name).
    """
    snapshots_path = run_dir / "edge_snapshots.csv"
    metrics_path = run_dir / "edge_metrics.csv"

    if snapshots_path.exists():
        df = pd.read_csv(snapshots_path)
        df["occ_ab"] = df["part_a_occupancy"] + df["part_b_occupancy"]
        df["time_sec"] = np.floor(df["timestamp_sec"] / bucket_sec) * bucket_sec
        agg = (
            df.groupby(["time_sec", "edge_id"], as_index=False)
            .agg(
                occ_ab=("occ_ab", "mean"),
                travel_time_ratio=("travel_time_ratio", "mean"),
            )
        )
        source_name = "edge_snapshots.csv"
    elif metrics_path.exists():
        df = pd.read_csv(metrics_path)
        agg = pd.DataFrame(
            {
                "time_sec": df["timestamp_bucket_start_sec"],
                "edge_id": df["edge_id"],
                "occ_ab": df["mean_part_a_occupancy"] + df["mean_part_b_occupancy"],
            }
        )
        source_name = "edge_metrics.csv"
    else:
        raise FileNotFoundError(
            f"Neither edge_snapshots.csv nor edge_metrics.csv found in {run_dir}"
        )

    if edge_meta_df is not None and not edge_meta_df.empty:
        meta_cols = edge_meta_df[["edge_id", "name", "highway", "capacity_ab"]].drop_duplicates("edge_id")
        agg = agg.merge(meta_cols, on="edge_id", how="left")
        agg["capacity_ab"] = agg["capacity_ab"].fillna(1.0).clip(lower=1.0)
        agg["occ_pct"] = (agg["occ_ab"] / agg["capacity_ab"]) * 100.0
    else:
        agg["name"] = agg["edge_id"]
        agg["highway"] = "unknown"
        agg["capacity_ab"] = np.nan
        agg["occ_pct"] = np.nan

    return agg, source_name


def plot_route_elongation_over_time(
    events_path: Path,
    out_path: Path,
    bucket_sec: float = 60.0,
    title_prefix: str = "",
) -> Optional[dict[str, float]]:
    """Generates and saves the network-wide route elongation (%) over time chart."""
    if not events_path.exists():
        print(f"[WARN] Skipping elongation plot: {events_path} does not exist.")
        return None

    events_df = pd.read_csv(events_path)
    series_df, overall = compute_elongation_series(events_df, bucket_sec=bucket_sec)
    if series_df.empty:
        print("[WARN] Skipping elongation plot: no ARRIVAL events with t_theoretical > 0.")
        return None

    t_min = series_df["bucket_start_sec"] / 60.0
    valid = series_df["mean"].notna()

    fig, (ax1, ax2) = plt.subplots(
        2,
        1,
        figsize=(12, 7.2),
        sharex=True,
        gridspec_kw={"height_ratios": [2.4, 1.0], "hspace": 0.14},
    )

    ax1.fill_between(
        t_min[valid],
        series_df.loc[valid, "p25"],
        series_df.loc[valid, "p75"],
        color="#3b82f6",
        alpha=0.22,
        label="Przedział P25–P75",
    )
    ax1.plot(
        t_min[valid],
        series_df.loc[valid, "mean"],
        color="#1d4ed8",
        linewidth=2.2,
        marker="o",
        markersize=3.5,
        label="Średnie wydłużenie w oknie",
    )
    ax1.plot(
        t_min[valid],
        series_df.loc[valid, "median"],
        color="#0f766e",
        linewidth=1.6,
        linestyle="--",
        label="Mediana w oknie",
    )
    ax1.axhline(
        overall["mean_elongation_pct"],
        color="#dc2626",
        linestyle=":",
        linewidth=1.5,
        label=f"Średnia globalna: {overall['mean_elongation_pct']:.1f}%",
    )
    ax1.set_ylabel("Wydłużenie czasu trasy [%]")
    ax1.set_title(
        f"{title_prefix}Procentowe wydłużenie trasy względem czasu oczekiwanego (cała sieć)".strip()
    )
    ax1.grid(True, linestyle="--", alpha=0.35)
    ax1.legend(loc="upper left", frameon=True)

    ax2.fill_between(t_min, 0, series_df["in_network"], color="#6366f1", alpha=0.25)
    ax2.plot(
        t_min,
        series_df["in_network"],
        color="#4338ca",
        linewidth=1.8,
        label="Pojazdy w sieci (koniec okna)",
    )
    ax2.set_ylabel("Pojazdy w sieci")
    ax2.set_xlabel("Czas symulacji [min]")
    ax2.grid(True, linestyle="--", alpha=0.35)

    ax2_arr = ax2.twinx()
    bar_w = max(0.2, (bucket_sec / 60.0) * 0.65)
    ax2_arr.bar(
        t_min,
        series_df["count"],
        width=bar_w,
        color="#10b981",
        alpha=0.32,
        label="Przyjazdy (ARRIVAL / okno)",
    )
    ax2_arr.set_ylabel("Przyjazdy / okno")

    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2_arr.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper left", frameon=True, fontsize=9)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return overall


def _short_edge_label(edge_id: str, name: str) -> str:
    if name == edge_id or not name:
        return edge_id
    parts = edge_id.split("_")
    if len(parts) >= 3 and parts[0] == "EDGE" and parts[1] == "M":
        suffix = f"M_{parts[2]}"
    elif len(parts) >= 2 and parts[0] == "EDGE":
        suffix = parts[1]
    else:
        suffix = edge_id
    clean_name = name if len(name) <= 28 else f"{name[:25]}..."
    return f"{clean_name} ({suffix})"


def plot_edge_heatmap(
    edge_ts_df: pd.DataFrame,
    out_path: Path,
    metric: str = "occ_pct",
    top_n: int = 35,
    include_connectors: bool = False,
    title_prefix: str = "",
) -> Path:
    """Generates a Time x Edge heatmap treating Part A + Part B as one road."""
    df = edge_ts_df.copy()
    if metric == "occ_pct" and df["occ_pct"].isna().all():
        metric = "occ_ab"

    if not include_connectors and (df["highway"] != "connector").any():
        df = df[df["highway"] != "connector"]

    edge_stats = (
        df.groupby(["edge_id", "name"], as_index=False)[metric]
        .agg(mean="mean", peak="max")
        .sort_values(["mean", "peak"], ascending=False)
    )
    selected_edges = edge_stats.head(top_n)
    selected_ids = selected_edges["edge_id"].tolist()

    pivot = (
        df[df["edge_id"].isin(selected_ids)]
        .pivot_table(index="edge_id", columns="time_sec", values=metric, aggfunc="mean", fill_value=0.0)
    )
    # Keep sorted from highest mean load at top
    pivot = pivot.reindex(index=selected_ids).fillna(0.0)
    pivot = pivot.reindex(sorted(pivot.columns), axis=1)

    labels = [
        _short_edge_label(eid, str(row_name))
        for eid, row_name in zip(selected_edges["edge_id"], selected_edges["name"])
    ]

    fig_h = max(5.5, min(14.0, 0.32 * len(selected_ids) + 2.2))
    fig, ax = plt.subplots(figsize=(14, fig_h))

    vmax = float(np.nanpercentile(pivot.to_numpy(), 99)) if pivot.size > 0 else 1.0
    if metric == "occ_pct":
        vmax = max(25.0, min(100.0, vmax))
        cbar_label = "Zapełnienie całej drogi A+B [% pojemności]"
    else:
        vmax = max(1.0, vmax)
        cbar_label = "Liczba pojazdów na całej drodze A+B"

    im = ax.imshow(
        pivot.to_numpy(),
        aspect="auto",
        interpolation="nearest",
        cmap="inferno",
        vmin=0.0,
        vmax=vmax,
    )

    time_cols_min = [c / 60.0 for c in pivot.columns]
    step = max(1, len(time_cols_min) // 12)
    xticks = np.arange(0, len(time_cols_min), step)
    ax.set_xticks(xticks)
    ax.set_xticklabels([f"{time_cols_min[i]:.0f}" for i in xticks])

    ax.set_yticks(np.arange(len(labels)))
    ax.set_yticklabels(labels, fontsize=8.5)
    ax.set_xlabel("Czas symulacji [min]")
    ax.set_ylabel("Droga (A + B łącznie)")
    ax.set_title(
        f"{title_prefix}Heatmapa: czas x krawędź (całe drogi A+B, Top {len(selected_ids)})".strip()
    )

    cbar = fig.colorbar(im, ax=ax, pad=0.02)
    cbar.set_label(cbar_label)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    return out_path


def _offset_polyline(coords: list[list[float]], offset_deg: float) -> list[tuple[float, float]]:
    """Shifts a lon/lat polyline slightly to the right of travel direction to separate opposing lanes."""
    if len(coords) < 2 or offset_deg == 0.0:
        return [(float(pt[0]), float(pt[1])) for pt in coords]

    pts = np.asarray(coords, dtype=float)
    lat_scale = math.cos(math.radians(float(np.mean(pts[:, 1]))))
    shifted = []
    for i in range(len(pts)):
        if i == 0:
            dx, dy = pts[1, 0] - pts[0, 0], pts[1, 1] - pts[0, 1]
        elif i == len(pts) - 1:
            dx, dy = pts[-1, 0] - pts[-2, 0], pts[-1, 1] - pts[-2, 1]
        else:
            dx, dy = pts[i + 1, 0] - pts[i - 1, 0], pts[i + 1, 1] - pts[i - 1, 1]

        dx_m = dx * lat_scale
        norm = math.hypot(dx_m, dy)
        if norm < 1e-12:
            shifted.append((float(pts[i, 0]), float(pts[i, 1])))
        else:
            # Right-hand normal vector in (x, y)
            nx = (dy / norm) * offset_deg / max(lat_scale, 0.2)
            ny = (-dx_m / norm) * offset_deg
            shifted.append((float(pts[i, 0] + nx), float(pts[i, 1] + ny)))
    return shifted


def animate_network_map(
    edge_ts_df: pd.DataFrame,
    edge_meta_df: pd.DataFrame,
    out_path: Path,
    metric: str = "occ_pct",
    fps: int = 6,
    max_frames: int = 120,
    title_prefix: str = "",
) -> Path:
    """Creates a color-coded animation (.gif or .mp4) of road congestion over time."""
    if edge_meta_df is None or edge_meta_df.empty:
        raise ValueError("Network metadata with coordinates is required for map animation.")

    valid_meta = edge_meta_df[edge_meta_df["coords"].map(len) >= 2].copy()
    if valid_meta.empty:
        raise ValueError("No edge coordinates found in network file for map animation.")

    if metric == "occ_pct" and edge_ts_df["occ_pct"].isna().all():
        metric = "occ_ab"

    all_pts = np.vstack([np.asarray(c, dtype=float) for c in valid_meta["coords"]])
    min_lon, min_lat = float(all_pts[:, 0].min()), float(all_pts[:, 1].min())
    max_lon, max_lat = float(all_pts[:, 0].max()), float(all_pts[:, 1].max())
    span = max(max_lon - min_lon, max_lat - min_lat, 1e-4)
    offset_deg = span * 0.0012

    connectors_df = valid_meta[valid_meta["highway"] == "connector"]
    roads_df = valid_meta[valid_meta["highway"] != "connector"]
    if roads_df.empty:
        roads_df = valid_meta
        connectors_df = valid_meta.iloc[0:0]

    road_ids = roads_df["edge_id"].tolist()
    road_segments = [_offset_polyline(c, offset_deg) for c in roads_df["coords"]]
    conn_segments = [[(float(p[0]), float(p[1])) for p in c] for c in connectors_df["coords"]]

    # Build time x edge matrix
    pivot = (
        edge_ts_df[edge_ts_df["edge_id"].isin(road_ids)]
        .pivot_table(index="time_sec", columns="edge_id", values=metric, aggfunc="mean", fill_value=0.0)
    )
    pivot = pivot.reindex(columns=road_ids, fill_value=0.0).sort_index()

    times = pivot.index.to_numpy(dtype=float)
    if len(times) > max_frames:
        idx = np.linspace(0, len(times) - 1, max_frames, dtype=int)
        times = times[idx]
        values_mat = pivot.to_numpy()[idx]
    else:
        values_mat = pivot.to_numpy()

    # Also track total active vehicles (A+B) on all roads per frame for HUD
    occ_pivot = (
        edge_ts_df[edge_ts_df["edge_id"].isin(road_ids)]
        .pivot_table(index="time_sec", columns="edge_id", values="occ_ab", aggfunc="mean", fill_value=0.0)
        .reindex(index=times, fill_value=0.0)
    )
    total_occ_per_frame = occ_pivot.to_numpy().sum(axis=1)

    vmax = float(np.nanpercentile(values_mat[values_mat > 0], 98)) if np.any(values_mat > 0) else 1.0
    if metric == "occ_pct":
        vmax = max(25.0, min(100.0, vmax))
        cbar_label = "Zapełnienie drogi A+B [% pojemności]"
    else:
        vmax = max(1.0, vmax)
        cbar_label = "Pojazdy na drodze A+B"

    cmap = mcolors.LinearSegmentedColormap.from_list(
        "traffic_heat",
        ["#22c55e", "#eab308", "#f97316", "#ef4444", "#991b1b"],
    ).copy()
    cmap.set_bad(color="#293241")

    fig, ax = plt.subplots(figsize=(10.5, 9.5), facecolor="#0b1120")
    ax.set_facecolor("#0b1120")

    if conn_segments:
        lc_conn = LineCollection(
            conn_segments,
            colors="#1e293b",
            linewidths=0.4,
            linestyles="dashed",
            alpha=0.55,
            zorder=1,
        )
        ax.add_collection(lc_conn)

    is_large_net = len(road_segments) > 200
    base_lw = 0.7 if is_large_net else 2.2
    active_lw = 2.0 if is_large_net else 4.2

    init_vals = np.ma.masked_where(values_mat[0] <= 0.05, values_mat[0])
    lc_roads = LineCollection(
        road_segments,
        cmap=cmap,
        norm=mcolors.Normalize(vmin=0.0, vmax=vmax, clip=True),
        linewidths=np.where(values_mat[0] > 0.05, active_lw, base_lw),
        alpha=0.92,
        zorder=3,
    )
    lc_roads.set_array(init_vals)
    ax.add_collection(lc_roads)

    margin_lon = span * 0.03
    margin_lat = span * 0.03
    ax.set_xlim(min_lon - margin_lon, max_lon + margin_lon)
    ax.set_ylim(min_lat - margin_lat, max_lat + margin_lat)
    lat_mid = 0.5 * (min_lat + max_lat)
    ax.set_aspect(1.0 / max(math.cos(math.radians(lat_mid)), 0.2))
    ax.axis("off")

    sm = plt.cm.ScalarMappable(cmap=cmap, norm=mcolors.Normalize(vmin=0.0, vmax=vmax))
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax, fraction=0.032, pad=0.02)
    cbar.set_label(cbar_label, color="#e2e8f0")
    cbar.ax.yaxis.set_tick_params(color="#e2e8f0")
    plt.setp(plt.getp(cbar.ax.axes, "yticklabels"), color="#e2e8f0")

    title_text = ax.set_title(
        f"{title_prefix}t = {times[0]:.0f} s ({times[0] / 60.0:.1f} min) | "
        f"Pojazdy na drogach: {total_occ_per_frame[0]:.0f}",
        color="#f8fafc",
        fontsize=12,
        pad=10,
    )

    def _update(frame_idx: int):
        vals = values_mat[frame_idx]
        masked = np.ma.masked_where(vals <= 0.05, vals)
        lc_roads.set_array(masked)
        # Scale linewidth smoothly with congestion
        ratio = np.clip(vals / vmax, 0.0, 1.0)
        lc_roads.set_linewidths(np.where(vals > 0.05, base_lw + (active_lw - base_lw) * ratio, base_lw))
        t_sec = times[frame_idx]
        title_text.set_text(
            f"{title_prefix}t = {t_sec:.0f} s ({t_sec / 60.0:.1f} min) | "
            f"Pojazdy na drogach: {total_occ_per_frame[frame_idx]:.0f}"
        )
        return (lc_roads, title_text)

    anim = FuncAnimation(
        fig,
        _update,
        frames=len(times),
        interval=max(40, int(1000 / max(fps, 1))),
        blit=False,
    )

    out_path.parent.mkdir(parents=True, exist_ok=True)
    if out_path.suffix.lower() == ".mp4" and shutil.which("ffmpeg"):
        anim.save(out_path, writer="ffmpeg", fps=fps, dpi=140)
    else:
        if out_path.suffix.lower() == ".mp4":
            out_path = out_path.with_suffix(".gif")
            print("[WARN] ffmpeg not found; saving animation as GIF instead.")
        anim.save(out_path, writer=PillowWriter(fps=fps), dpi=130)

    plt.close(fig)
    return out_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Analyze and visualize mesoscopic traffic simulation outputs."
    )
    parser.add_argument(
        "run_dir",
        type=Path,
        help="Path to simulation output directory (containing summary.json, edge_metrics.csv, etc.).",
    )
    parser.add_argument(
        "--network",
        type=Path,
        default=None,
        help="Path to network JSON file. Auto-detected if omitted.",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Output directory for charts/animations (default: <run_dir>/analysis).",
    )
    parser.add_argument(
        "--bucket-sec",
        type=float,
        default=60.0,
        help="Time aggregation bucket in seconds for plots and heatmap (default: 60.0).",
    )
    parser.add_argument(
        "--heatmap-metric",
        choices=["occ_pct", "occ_ab"],
        default="occ_pct",
        help="Heatmap/map metric for A+B roads: occ_pct (%% capacity) or occ_ab (vehicles).",
    )
    parser.add_argument(
        "--top-edges",
        type=int,
        default=35,
        help="Number of top congested edges to display on the heatmap (default: 35).",
    )
    parser.add_argument(
        "--include-connectors",
        action="store_true",
        help="Include virtual centroid connectors in the heatmap ranking.",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=6,
        help="Frames per second for the congestion map animation (default: 6).",
    )
    parser.add_argument(
        "--max-frames",
        type=int,
        default=120,
        help="Maximum frames to sample for the animation (default: 120).",
    )
    parser.add_argument(
        "--anim-format",
        choices=["gif", "mp4"],
        default="gif",
        help="Animation file format (default: gif).",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    run_dir = args.run_dir.resolve()
    if not run_dir.exists():
        raise FileNotFoundError(f"Run directory does not exist: {run_dir}")

    out_dir = args.out_dir.resolve() if args.out_dir else (run_dir / "analysis")
    out_dir.mkdir(parents=True, exist_ok=True)

    # Peek edge IDs for network auto-detection if needed
    edge_ids: set[str] = set()
    for fname in ("edge_snapshots.csv", "edge_metrics.csv"):
        fpath = run_dir / fname
        if fpath.exists():
            edge_ids = set(pd.read_csv(fpath, usecols=["edge_id"])["edge_id"].unique())
            break

    network_path = args.network.resolve() if args.network else infer_network_path(run_dir, edge_ids)
    edge_meta_df = None
    if network_path is not None:
        print(f"[INFO] Using network: {network_path}")
        _, edge_meta_df = load_network_metadata(network_path)
    else:
        print("[WARN] Network JSON not found; proceeding without geometry/capacity metadata.")

    title_prefix = f"[{run_dir.name}] "

    # 1. Route elongation (%) over time
    elong_path = out_dir / "route_elongation_over_time.png"
    overall = plot_route_elongation_over_time(
        run_dir / "vehicle_events.csv",
        elong_path,
        bucket_sec=args.bucket_sec,
        title_prefix=title_prefix,
    )
    if overall:
        print(
            f"[1/3] Saved route elongation plot: {elong_path} "
            f"(mean={overall['mean_elongation_pct']:.2f}%, median={overall['median_elongation_pct']:.2f}%)"
        )

    # 2. Time x Edge (A+B) heatmap
    edge_ts_df, source_name = load_combined_edge_timeseries(
        run_dir, edge_meta_df, bucket_sec=args.bucket_sec
    )
    print(f"[INFO] Loaded combined A+B edge series from {source_name} ({len(edge_ts_df)} rows).")

    heatmap_path = out_dir / "edge_occupancy_heatmap.png"
    plot_edge_heatmap(
        edge_ts_df,
        heatmap_path,
        metric=args.heatmap_metric,
        top_n=args.top_edges,
        include_connectors=args.include_connectors,
        title_prefix=title_prefix,
    )
    print(f"[2/3] Saved Time x Edge (A+B) heatmap: {heatmap_path}")

    # 3. Animated congestion map
    if edge_meta_df is not None:
        anim_path = out_dir / f"network_congestion_map.{args.anim_format}"
        saved_anim = animate_network_map(
            edge_ts_df,
            edge_meta_df,
            anim_path,
            metric=args.heatmap_metric,
            fps=args.fps,
            max_frames=args.max_frames,
            title_prefix=title_prefix,
        )
        print(f"[3/3] Saved congestion map animation: {saved_anim}")
    else:
        print("[3/3] Skipping map animation because no network JSON was provided/found.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
