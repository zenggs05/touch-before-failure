"""Plot W3 full-step contact evidence from saved CSV/JSON, never rerun physics.

The case matrix and threshold sensitivity are descriptive views of the fixed
conditions in w3_suite.json. A slip *proxy* event is not a measured incipient
slip or a forecast of task failure.
"""

from __future__ import annotations

import argparse
import csv
import json
from itertools import pairwise
from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
OUTCOME_ORDER = ("SUCCESS", "OBJECT_DROPPED", "GRASP_TIMEOUT", "COLLISION_FAILURE", "RUN_ERROR")


def _read_rows(path: Path) -> list[dict]:
    if not path.is_file():
        raise FileNotFoundError(path)
    with path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError(f"empty trajectory: {path}")
    required = {
        "time_s",
        "command_phase",
        "either_side_tangent_speed_weighted_max_m_s",
        "left_normal_force_sum_n",
        "right_normal_force_sum_n",
        "left_tangent_force_norm_sum_n",
        "right_tangent_force_norm_sum_n",
        "bilateral_force_valid",
        "object_clearance_m",
    }
    missing = required - rows[0].keys()
    if missing:
        raise ValueError(f"trajectory {path} missing columns: {sorted(missing)}")
    times = [float(row["time_s"]) for row in rows]
    if any(current <= previous for previous, current in pairwise(times)):
        raise ValueError(f"non-increasing sample time: {path}")
    return rows


def _float_column(rows: list[dict], key: str) -> np.ndarray:
    return np.array([float(row[key]) if row.get(key) not in ("", None) else np.nan for row in rows])


def _choose_cases(cases: list[dict]) -> dict[str, dict | None]:
    cases = [case for case in cases if case.get("status") == "completed" and case.get("trajectory_csv")]
    event = next((case for case in cases if case.get("slip_proxy_events")), None)
    no_event = next(
        (
            case
            for case in cases
            if not case.get("slip_proxy_events")
            and case.get("label_counts", {}).get("TRANSIENT", 0) > 0
        ),
        None,
    )
    if no_event is None:
        no_event = next((case for case in cases if not case.get("slip_proxy_events")), None)
    failure = next((case for case in cases if case.get("outcome") != "SUCCESS"), None)
    return {"event": event, "no_confirmed_event": no_event, "task_failure": failure}


def _plot_trace(
    input_dir: Path,
    output_path: Path,
    case: dict,
    category: str,
    speed_threshold_m_s: float,
    min_force_n: float,
) -> dict:
    import matplotlib.pyplot as plt

    relative_csv = case["trajectory_csv"]
    path = (input_dir / relative_csv).resolve()
    if not path.is_relative_to(input_dir.resolve()):
        raise ValueError(f"trajectory path escapes input directory: {relative_csv}")
    rows = _read_rows(path)
    if "full_step_row_count" in case and len(rows) != case["full_step_row_count"]:
        raise ValueError(f"row count differs from summary for {case['case_id']}")

    time = _float_column(rows, "time_s")
    speed = _float_column(rows, "either_side_tangent_speed_weighted_max_m_s")
    left_force = _float_column(rows, "left_normal_force_sum_n")
    right_force = _float_column(rows, "right_normal_force_sum_n")
    left_tangent = _float_column(rows, "left_tangent_force_norm_sum_n")
    right_tangent = _float_column(rows, "right_tangent_force_norm_sum_n")
    clearance = _float_column(rows, "object_clearance_m")
    bilateral = _float_column(rows, "bilateral_force_valid")
    phase = [row["command_phase"] for row in rows]
    events = case.get("slip_proxy_events", [])

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True)
    axes[0].plot(time, speed, color="tab:purple", linewidth=1.2, label="Relative tangent speed")
    axes[0].axhline(
        speed_threshold_m_s, color="black", linestyle="--", linewidth=1,
        label="Predeclared speed threshold",
    )
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].plot(time, left_force, color="tab:blue", label="Left local-normal force sum")
    axes[1].plot(time, right_force, color="tab:orange", label="Right local-normal force sum")
    axes[1].plot(time, left_tangent, color="tab:blue", linestyle="--",
                 label="Left sum of tangent-force norms")
    axes[1].plot(time, right_tangent, color="tab:orange", linestyle="--",
                 label="Right sum of tangent-force norms")
    axes[1].axhline(min_force_n, color="black", linestyle="--", linewidth=1,
                    label="Per-side force gate")
    axes[1].set_ylabel("Contact force (N)")
    axes[1].legend(loc="upper right", fontsize=8)
    axes[1].text(0.01, 0.98, "Dashed: sum of pointwise magnitudes, not signed net force",
                 transform=axes[1].transAxes, va="top", fontsize=7)

    axes[2].plot(time, clearance, color="tab:blue", label="Object bottom clearance")
    clearance_gate = float(case.get("task_config", {}).get("lift_threshold_m", 0.035))
    axes[2].axhline(clearance_gate, color="black", linestyle=":", linewidth=1,
                    label="W2 task clearance gate")
    axes[2].set_ylabel("Clearance (m)")
    axes[2].legend(loc="upper right", fontsize=8)

    axes[3].step(time, bilateral, where="post", color="tab:green",
                 label="Both sides above force gate")
    axes[3].set(ylabel="Force gate", xlabel="Simulation time (s)", ylim=(-0.1, 1.25))
    axes[3].legend(loc="upper right", fontsize=8)

    for index in range(1, len(rows)):
        if phase[index] != phase[index - 1]:
            for ax in axes:
                ax.axvline(time[index], color="gray", alpha=0.35, linewidth=0.8)
            axes[3].text(time[index], 1.06, phase[index], rotation=90, fontsize=7)
    for event in events:
        for ax in axes:
            ax.axvspan(event["onset_time_s"], event["end_time_s"],
                       color="tab:red", alpha=0.14)
            ax.axvline(event["causal_confirmation_time_s"], color="tab:red",
                       linestyle=":", alpha=0.75, linewidth=1)

    annotation_note = (
        "Shading: retrospective event window; red dotted line: first causal confirmation"
        if events else "No confirmed proxy event; no event window or confirmation marker"
    )
    fig.suptitle(
        f"W3 {category.replace('_', ' ')} | {case['case_id']} | "
        f"task={case['outcome']} | proxy events={len(events)}\n"
        f"{annotation_note}"
    )
    fig.tight_layout()
    fig.savefig(output_path, dpi=160)
    plt.close(fig)
    return {
        "case_id": case["case_id"],
        "trajectory_csv": relative_csv,
        "output_figure": output_path.name,
        "task_outcome": case["outcome"],
        "proxy_event_count": len(events),
        "sampled_rows": len(rows),
    }


def _plot_matrix(cases: list[dict], output_path: Path) -> dict:
    import matplotlib.pyplot as plt
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib.patches import Patch

    positions = list(dict.fromkeys(case["position_id"] for case in cases))
    mus = sorted({float(case["pad_slide_mu_set"]) for case in cases}, reverse=True)
    outcome_to_index = {name: index for index, name in enumerate(OUTCOME_ORDER)}
    outcome_grid = np.full((len(mus), len(positions)), np.nan)
    event_grid = np.full((len(mus), len(positions)), np.nan)
    duplicate = []
    for case in cases:
        row = mus.index(float(case["pad_slide_mu_set"]))
        col = positions.index(case["position_id"])
        if not np.isnan(outcome_grid[row, col]):
            duplicate.append((case["position_id"], case["pad_slide_mu_set"]))
            continue
        outcome = case.get("outcome", "RUN_ERROR")
        if outcome not in outcome_to_index:
            raise ValueError(f"unknown task outcome: {outcome}")
        outcome_grid[row, col] = outcome_to_index[outcome]
        if case.get("status") == "completed":
            event_grid[row, col] = len(case.get("slip_proxy_events", []))
    if duplicate:
        raise ValueError(f"duplicate matrix cells: {duplicate}")

    colors = ("#4caf50", "#e57373", "#ffb74d", "#9575cd", "#616161")
    cmap = ListedColormap(colors)
    cmap.set_bad("#eeeeee")
    norm = BoundaryNorm(np.arange(-0.5, len(colors) + 0.5, 1), cmap.N)
    fig, axes = plt.subplots(2, 1, figsize=(max(12, len(positions) * 0.85), 7), sharex=True)
    axes[0].imshow(np.ma.masked_invalid(outcome_grid), cmap=cmap, norm=norm, aspect="auto")
    axes[0].set_title("W3 task outcomes (one deterministic episode per matrix cell)")
    axes[0].legend(
        handles=[Patch(color=color, label=label) for color, label in zip(colors, OUTCOME_ORDER, strict=True)],
        ncol=5, loc="upper center", bbox_to_anchor=(0.5, 1.25), fontsize=8,
    )

    counts = np.ma.masked_invalid(event_grid)
    max_events = int(np.nanmax(event_grid)) if np.isfinite(event_grid).any() else 0
    im = axes[1].imshow(counts, cmap="magma", aspect="auto", vmin=0,
                        vmax=max(1, max_events))
    fig.colorbar(im, ax=axes[1], label="Confirmed slip-proxy runs", fraction=0.025)
    axes[1].set_title("Offline confirmed proxy-event count; not a failure forecast")
    for ax in axes:
        ax.set_yticks(range(len(mus)), [f"pad μ={mu:g}" for mu in mus])
        ax.set_xticks(range(len(positions)))
        for row in range(len(mus)):
            for col in range(len(positions)):
                if np.isnan(outcome_grid[row, col]):
                    continue
                if ax is axes[0]:
                    value = {"SUCCESS": "S", "OBJECT_DROPPED": "D", "GRASP_TIMEOUT": "T",
                             "COLLISION_FAILURE": "C", "RUN_ERROR": "E"}[
                                 OUTCOME_ORDER[int(outcome_grid[row, col])]
                             ]
                else:
                    value = "?" if np.isnan(event_grid[row, col]) else str(int(event_grid[row, col]))
                text_color = "black"
                if ax is axes[1] and not np.isnan(event_grid[row, col]):
                    red, green, blue, _ = im.cmap(im.norm(event_grid[row, col]))
                    brightness = 0.2126 * red + 0.7152 * green + 0.0722 * blue
                    text_color = "black" if brightness > 0.6 else "white"
                ax.text(col, row, value, ha="center", va="center", fontsize=8,
                        color=text_color)
    axes[1].set_xticklabels(positions, rotation=50, ha="right")
    axes[1].set_xlabel("Predeclared initial-position ID")
    fig.suptitle(f"W3 fixed-condition matrix: {len(cases)} recorded cases; "
                 f"{np.isfinite(outcome_grid).sum()} unique cells")
    fig.tight_layout()
    fig.savefig(output_path, dpi=160)
    plt.close(fig)
    return {
        "case_count": len(cases),
        "position_count": len(positions),
        "pad_mu_count": len(mus),
        "populated_cells": int(np.isfinite(outcome_grid).sum()),
        "missing_cells": int(np.isnan(outcome_grid).sum()),
    }


def _plot_sensitivity(sensitivity: list[dict], output_path: Path) -> dict:
    import matplotlib.pyplot as plt

    if not sensitivity:
        raise ValueError("w3_suite.json has no threshold-sensitivity results")
    thresholds = sorted({float(item["speed_threshold_m_s"]) for item in sensitivity})
    windows = sorted({int(item["consecutive_steps"]) for item in sensitivity})
    events = np.full((len(windows), len(thresholds)), np.nan)
    cases = np.full_like(events, np.nan)
    for item in sensitivity:
        row = windows.index(int(item["consecutive_steps"]))
        col = thresholds.index(float(item["speed_threshold_m_s"]))
        if not np.isnan(events[row, col]):
            raise ValueError("duplicate sensitivity setting")
        events[row, col] = int(item["total_events"])
        cases[row, col] = int(item["cases_with_events"])

    fig, axes = plt.subplots(1, 2, figsize=(10, 4.4))
    for ax, matrix, title in (
        (axes[0], events, "Confirmed proxy runs across all cases"),
        (axes[1], cases, "Cases with ≥1 confirmed proxy run"),
    ):
        im = ax.imshow(np.ma.masked_invalid(matrix), cmap="viridis", aspect="auto", vmin=0,
                       vmax=max(1, int(np.nanmax(matrix))))
        fig.colorbar(im, ax=ax, fraction=0.047)
        ax.set_title(title)
        ax.set_xticks(range(len(thresholds)), [f"{value:g}" for value in thresholds])
        ax.set_yticks(range(len(windows)), [str(value) for value in windows])
        ax.set(xlabel="Speed threshold (m/s)", ylabel="Consecutive 2-ms steps")
        for row in range(len(windows)):
            for col in range(len(thresholds)):
                if not np.isnan(matrix[row, col]):
                    ax.text(col, row, str(int(matrix[row, col])), ha="center", va="center",
                            color="white", fontsize=10)
    fig.suptitle("W3 predeclared sensitivity grid; descriptive, not threshold selection")
    fig.tight_layout()
    fig.savefig(output_path, dpi=160)
    plt.close(fig)
    return {"settings_count": len(sensitivity), "missing_cells": int(np.isnan(events).sum())}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-dir", type=Path, default=PROJECT_ROOT / "reports/data/w03")
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "reports/figures/w03")
    args = parser.parse_args()
    input_dir = args.input_dir.resolve()
    output_dir = args.output_dir.resolve()
    suite = json.loads((input_dir / "w3_suite.json").read_text(encoding="utf-8"))
    cases = suite.get("cases", [])
    if not cases:
        raise ValueError("w3_suite.json contains no recorded cases")
    config = suite.get("primary_label_config", suite.get("label_config", {}))
    speed_threshold = float(config.get("speed_threshold_m_s", 0.10))
    min_force = float(config.get("min_side_normal_force_n", 0.05))
    output_dir.mkdir(parents=True, exist_ok=True)

    selected = _choose_cases(cases)
    manifest: dict = {
        "source_summary": "w3_suite.json",
        "source_case_count": len(cases),
        "primary_speed_threshold_m_s": speed_threshold,
        "primary_min_side_normal_force_n": min_force,
        "selected_traces": {},
        "missing_trace_categories": [],
    }
    for category, case in selected.items():
        if case is None:
            manifest["missing_trace_categories"].append(category)
            continue
        output_name = f"{category}_trace.png"
        manifest["selected_traces"][category] = _plot_trace(
            input_dir, output_dir / output_name, case, category, speed_threshold, min_force
        )
    manifest["matrix"] = _plot_matrix(cases, output_dir / "condition_matrix.png")
    manifest["sensitivity"] = _plot_sensitivity(
        suite.get("sensitivity", []), output_dir / "threshold_sensitivity.png"
    )
    (output_dir / "plot_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"W3 plots: {output_dir}")
    print(f"Selected: {manifest['selected_traces']}")
    print(f"Missing categories: {manifest['missing_trace_categories']}")
    print(f"Matrix: {manifest['matrix']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
