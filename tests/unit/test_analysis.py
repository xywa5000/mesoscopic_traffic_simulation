import json
from pathlib import Path

import pandas as pd

from scripts.analysis.visualize_results import (
    compute_edge_capacity,
    compute_elongation_series,
    load_combined_edge_timeseries,
    plot_edge_heatmap,
    plot_route_elongation_over_time,
)


def test_compute_edge_capacity_matches_engine_rules() -> None:
    edge = {
        "part_a": {"length_m": 1.3, "lanes_count": 3},
        "part_b": {"length_m": 50.0, "lanes_count": 2},
    }
    # Part A: max(1, floor(1.3 / 7.0)) * 3 = 3
    # Part B: max(1, floor(50.0 / 7.0)) * 2 = 7 * 2 = 14
    assert compute_edge_capacity(edge) == 17


def test_compute_elongation_series_and_plot(tmp_path: Path) -> None:
    events = pd.DataFrame(
        [
            {
                "event_type": "SPAWN",
                "timestamp": 10.0,
                "vehicle_id": 0,
                "t_spawn": 10.0,
                "t_real": 0.0,
                "t_theoretical": 20.0,
            },
            {
                "event_type": "SPAWN",
                "timestamp": 20.0,
                "vehicle_id": 1,
                "t_spawn": 20.0,
                "t_real": 0.0,
                "t_theoretical": 20.0,
            },
            {
                "event_type": "ARRIVAL",
                "timestamp": 35.0,
                "vehicle_id": 0,
                "t_spawn": 10.0,
                "t_real": 25.0,
                "t_theoretical": 20.0,
            },
            {
                "event_type": "ARRIVAL",
                "timestamp": 70.0,
                "vehicle_id": 1,
                "t_spawn": 20.0,
                "t_real": 50.0,
                "t_theoretical": 20.0,
            },
        ]
    )
    series, overall = compute_elongation_series(events, bucket_sec=60.0)
    assert len(series) == 2
    assert series.loc[0, "mean"] == 25.0  # (25 - 20) / 20 * 100
    assert series.loc[1, "mean"] == 150.0  # (50 - 20) / 20 * 100
    assert series.loc[0, "in_network"] == 1
    assert series.loc[1, "in_network"] == 0
    assert overall["arrivals_count"] == 2
    assert overall["mean_elongation_pct"] == 87.5

    events_csv = tmp_path / "vehicle_events.csv"
    events.to_csv(events_csv, index=False)
    out_png = tmp_path / "elongation.png"
    res = plot_route_elongation_over_time(events_csv, out_png, bucket_sec=60.0)
    assert res is not None
    assert out_png.exists() and out_png.stat().st_size > 0


def test_combined_ab_heatmap_from_metrics_and_snapshots(tmp_path: Path) -> None:
    net_meta = pd.DataFrame(
        [
            {"edge_id": "E1", "name": "Main St", "highway": "primary", "capacity_ab": 10},
            {"edge_id": "E2", "name": "Side St", "highway": "secondary", "capacity_ab": 5},
        ]
    )

    metrics_df = pd.DataFrame(
        [
            {
                "timestamp_bucket_start_sec": 0.0,
                "timestamp_bucket_end_sec": 60.0,
                "edge_id": "E1",
                "exited_vehicles": 2,
                "flow_vph": 120.0,
                "mean_part_a_occupancy": 3.0,
                "mean_part_b_occupancy": 2.0,
                "mean_travel_time_sec": 30.0,
            },
            {
                "timestamp_bucket_start_sec": 0.0,
                "timestamp_bucket_end_sec": 60.0,
                "edge_id": "E2",
                "exited_vehicles": 1,
                "flow_vph": 60.0,
                "mean_part_a_occupancy": 1.0,
                "mean_part_b_occupancy": 1.5,
                "mean_travel_time_sec": 40.0,
            },
        ]
    )
    metrics_df.to_csv(tmp_path / "edge_metrics.csv", index=False)

    ts_df, src = load_combined_edge_timeseries(tmp_path, net_meta, bucket_sec=60.0)
    assert src == "edge_metrics.csv"
    assert ts_df.loc[ts_df["edge_id"] == "E1", "occ_ab"].iloc[0] == 5.0
    assert ts_df.loc[ts_df["edge_id"] == "E1", "occ_pct"].iloc[0] == 50.0
    assert ts_df.loc[ts_df["edge_id"] == "E2", "occ_pct"].iloc[0] == 50.0

    # Snapshots take precedence when present
    snaps_df = pd.DataFrame(
        [
            {
                "timestamp_sec": 10.0,
                "edge_id": "E1",
                "part_a_occupancy": 4,
                "part_b_occupancy": 4,
                "travel_time_sec": 40.0,
                "free_travel_time_sec": 20.0,
                "delay_sec": 20.0,
                "travel_time_ratio": 2.0,
                "mean_speed_kmh": 25.0,
                "free_speed_kmh": 50.0,
                "speed_ratio": 0.5,
            }
        ]
    )
    snaps_df.to_csv(tmp_path / "edge_snapshots.csv", index=False)
    ts_snap_df, src_snap = load_combined_edge_timeseries(tmp_path, net_meta, bucket_sec=60.0)
    assert src_snap == "edge_snapshots.csv"
    assert ts_snap_df.loc[0, "occ_ab"] == 8.0
    assert ts_snap_df.loc[0, "occ_pct"] == 80.0

    heatmap_png = tmp_path / "heatmap.png"
    plot_edge_heatmap(ts_snap_df, heatmap_png)
    assert heatmap_png.exists() and heatmap_png.stat().st_size > 0
