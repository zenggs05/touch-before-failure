"""Run W3 pilot or the preregistered 13-position x 3-friction matrix.

The pilot is separate from the formal denominator. Every formal condition has
one metadata record even if its simulation raises an exception. No result is
discarded or relabelled on the basis of its outcome.
"""

from __future__ import annotations

import argparse
import hashlib
import platform
import subprocess
import sys
import traceback
from collections import Counter
from dataclasses import asdict
from datetime import datetime
from itertools import pairwise
from pathlib import Path
from zoneinfo import ZoneInfo

import mujoco
import numpy as np

from touch_before_failure.w1_simulation import write_csv, write_json
from touch_before_failure.w2_pinch_lift import MODEL_PATH, TaskConfig
from touch_before_failure.w3_contact import (
    SlipProxyConfig,
    downsample_event_visibility,
    run_contact_episode,
    scan_slip_proxy_runs,
)

ROOT = Path(__file__).resolve().parents[1]
MASTER_SEED = 20261225
PAD_MUS = (1.5, 0.6, 0.2)
FIXED_POSITIONS: tuple[tuple[str, tuple[float, float]], ...] = (
    ("center", (0.0, 0.0)),
    ("x_plus_10mm", (0.010, 0.0)),
    ("x_minus_10mm", (-0.010, 0.0)),
    ("y_plus_5mm", (0.0, 0.005)),
    ("y_minus_5mm", (0.0, -0.005)),
    ("diag_plus_15_8mm", (0.015, 0.008)),
    ("diag_minus_15_8mm", (-0.015, -0.008)),
    ("diag_plus_25_15mm", (0.025, 0.015)),
    ("diag_minus_25_15mm", (-0.025, -0.015)),
)
SENSITIVITY_SPEEDS = (0.05, 0.10, 0.20)
SENSITIVITY_WINDOWS = (5, 10, 20)


def local_now() -> str:
    return datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(timespec="seconds")


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git_head() -> str:
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, capture_output=True, text=True, check=True
    )
    return result.stdout.strip()


def git_dirty() -> bool:
    result = subprocess.run(
        ["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True, check=True
    )
    return bool(result.stdout.strip())


def model_binary_hash(pad_mu: float, object_mu: float | None = None) -> str:
    """Hash the compiled MJB *after* applying this case's friction variant."""
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    for name in ("left_pad", "right_pad"):
        model.geom_friction[model.geom(name).id, 0] = pad_mu
    if object_mu is not None:
        model.geom_friction[model.geom("object_geom").id, 0] = object_mu
    buf = np.empty(mujoco.mj_sizeModel(model), dtype=np.uint8)
    mujoco.mj_saveModel(model, buffer=buf)
    return hashlib.sha256(buf.tobytes()).hexdigest()


def positions() -> list[dict]:
    result = [
        {
            "position_id": name,
            "source": "fixed_w2_matrix",
            "raw_draw_xy_m": None,
            "applied_xy_m": [xy[0], xy[1]],
        }
        for name, xy in FIXED_POSITIONS
    ]
    rng = np.random.default_rng(MASTER_SEED)
    for index in range(1, 5):
        raw_x = float(rng.uniform(-0.020, 0.020))
        raw_y = float(rng.uniform(-0.010, 0.010))
        result.append(
            {
                "position_id": f"seeded_{index:02d}",
                "source": "numpy_default_rng",
                "raw_draw_xy_m": [raw_x, raw_y],
                "applied_xy_m": [float(np.round(raw_x, 6)), float(np.round(raw_y, 6))],
            }
        )
    return result


def pilot_specs() -> list[dict]:
    return [
        {"case_id": "pilot_center_nominal", "position_id": "center", "xy": (0.0, 0.0), "pad_mu": 1.5},
        {
            "case_id": "pilot_known_offset",
            "position_id": "diag_plus_25_15mm",
            "xy": (0.025, 0.015),
            "pad_mu": 1.5,
        },
        {"case_id": "pilot_center_low_pad_mu", "position_id": "center", "xy": (0.0, 0.0), "pad_mu": 0.2},
        {
            "case_id": "pilot_no_close",
            "position_id": "center",
            "xy": (0.0, 0.0),
            "pad_mu": 1.5,
            "task_config": TaskConfig(grasp_target_m=0.0),
        },
        {
            "case_id": "pilot_object_mu_only",
            "position_id": "center",
            "xy": (0.0, 0.0),
            "pad_mu": 1.5,
            "object_mu": 0.2,
        },
    ]


def formal_specs(position_rows: list[dict]) -> list[dict]:
    return [
        {
            "case_id": f"mu_{str(mu).replace('.', 'p')}__{row['position_id']}",
            "position_id": row["position_id"],
            "xy": tuple(row["applied_xy_m"]),
            "pad_mu": mu,
        }
        for mu in PAD_MUS
        for row in position_rows
    ]


def _regular_grid_seen(step_rows: list[dict], run: dict, stride: int) -> bool:
    return any(
        index % stride == 0
        and run["onset_time_s"] <= row["time_s"] <= run["end_time_s"]
        for index, row in enumerate(step_rows)
    )


def assess_case(step_rows: list[dict], case: dict) -> tuple[list[dict], list[dict]]:
    """Compute all nine predeclared sensitivity rules and two sample grids."""
    sensitivity: list[dict] = []
    event_rows: list[dict] = []
    first_loss = case.get("first_bilateral_force_validity_loss_time_s")
    first_geometric_loss = case.get("first_bilateral_geometric_contact_loss_time_s")
    first_recontact = case.get("first_table_recontact_after_departure_time_s")
    for speed in SENSITIVITY_SPEEDS:
        for window in SENSITIVITY_WINDOWS:
            config = SlipProxyConfig(speed_threshold_m_s=speed, consecutive_steps=window)
            events, runs = scan_slip_proxy_runs(step_rows, config)
            sensitivity.append(
                {
                    "speed_threshold_m_s": speed,
                    "consecutive_steps": window,
                    "event_count": len(events),
                    "candidate_run_count": len(runs),
                    "transient_run_count": len(runs) - len(events),
                    "phase_at_onset_counts": dict(Counter(e["phase_at_onset"] for e in events)),
                }
            )
            for event_index, event in enumerate(events, 1):
                confirm = event["causal_confirmation_time_s"]
                event_rows.append(
                    {
                        "case_id": case["case_id"],
                        "outcome": case["outcome"],
                        "speed_threshold_m_s": speed,
                        "consecutive_steps": window,
                        "event_index": event_index,
                        **event,
                        "first_bilateral_force_loss_time_s": first_loss,
                        "confirmation_minus_first_force_loss_s": (
                            confirm - first_loss if first_loss is not None else None
                        ),
                        "first_bilateral_geometric_loss_time_s": first_geometric_loss,
                        "confirmation_minus_first_geometric_loss_s": (
                            confirm - first_geometric_loss
                            if first_geometric_loss is not None else None
                        ),
                        "first_table_recontact_time_s": first_recontact,
                        "confirmation_minus_first_table_recontact_s": (
                            confirm - first_recontact if first_recontact is not None else None
                        ),
                    }
                )
    main_events, main_runs = scan_slip_proxy_runs(step_rows, SlipProxyConfig())
    case["sensitivity"] = sensitivity
    case["sampling_visibility"] = {}
    for stride in (5, 10):
        observed = downsample_event_visibility(step_rows, main_events, stride)
        transient = [run for run in main_runs if not run["confirmed"]]
        observed["transient_candidate_run_count"] = len(transient)
        observed["transient_runs_with_regular_grid_sample"] = sum(
            _regular_grid_seen(step_rows, run, stride) for run in transient
        )
        observed["transient_runs_missed_by_regular_grid"] = (
            len(transient) - observed["transient_runs_with_regular_grid_sample"]
        )
        case["sampling_visibility"][f"every_{stride}_steps"] = observed
    return sensitivity, event_rows


def run_one(output_dir: Path, spec: dict, mode: str, run_head: str) -> tuple[dict, list[dict]]:
    case_id = spec["case_id"]
    xy = tuple(spec["xy"])
    pad_mu = float(spec["pad_mu"])
    object_mu = spec.get("object_mu")
    task_config = spec.get("task_config")
    record = {
        "case_id": case_id,
        "mode": mode,
        "position_id": spec["position_id"],
        "object_xy_initial_m": list(xy),
        "pad_slide_mu_set": pad_mu,
        "object_slide_mu_override": object_mu,
        "task_config": asdict(task_config or TaskConfig()),
        "git_commit_at_run": run_head,
        "model_binary_sha256": model_binary_hash(pad_mu, object_mu),
        "model_source_sha256": sha256_file(MODEL_PATH),
        "started_at": local_now(),
    }
    try:
        steps, points, summary = run_contact_episode(
            case_id,
            xy,
            pad_mu,
            SlipProxyConfig(),
            task_config=task_config,
            object_slide_mu_override=object_mu,
            include_point_rows=True,
        )
        if len(steps) < 2 or abs(steps[1]["time_s"] - steps[0]["time_s"] - 0.002) > 1e-9:
            raise AssertionError("first physical sampling interval is not 0.002 s")
        if any(b["step_index"] != a["step_index"] + 1 for a, b in pairwise(steps)):
            raise AssertionError("physical-step index gap detected")
        observed_mu = summary["effective_pad_object_slide_mu_observed"]
        config_valid = None if not observed_mu else all(abs(mu - pad_mu) < 1e-8 for mu in observed_mu)
        if config_valid is False:
            raise AssertionError(f"effective contact friction {observed_mu} != pad setting {pad_mu}")
        trajectory = f"cases/{case_id}.csv"
        point_file = f"points/{case_id}.csv" if points else None
        write_csv(output_dir / trajectory, steps)
        if point_file is not None:
            write_csv(output_dir / point_file, points)
        record.update(summary)
        record.update(
            {
                "status": "completed",
                "effective_friction_check": "not_observed" if config_valid is None else "passed",
                "trajectory_csv": trajectory,
                "contact_points_csv": point_file,
            }
        )
        _, events = assess_case(steps, record)
    except Exception as exc:  # noqa: BLE001 - Preserve every failed condition in denominator.
        record.update(
            {
                "status": "error",
                "error_type": type(exc).__name__,
                "error_message": str(exc),
                "traceback": traceback.format_exc(),
            }
        )
        events = []
    record["completed_at"] = local_now()
    record["metadata_json"] = f"metadata/{case_id}.json"
    write_json(output_dir / record["metadata_json"], record)
    return record, events


def aggregate_sensitivity(cases: list[dict]) -> list[dict]:
    results = []
    for speed in SENSITIVITY_SPEEDS:
        for window in SENSITIVITY_WINDOWS:
            entries = [
                next(
                    item for item in case["sensitivity"]
                    if item["speed_threshold_m_s"] == speed and item["consecutive_steps"] == window
                )
                for case in cases if case["status"] == "completed"
            ]
            phase_counts: Counter = Counter()
            for entry in entries:
                phase_counts.update(entry["phase_at_onset_counts"])
            results.append(
                {
                    "speed_threshold_m_s": speed,
                    "consecutive_steps": window,
                    "total_events": sum(e["event_count"] for e in entries),
                    "cases_with_events": sum(e["event_count"] > 0 for e in entries),
                    "candidate_runs": sum(e["candidate_run_count"] for e in entries),
                    "transient_runs": sum(e["transient_run_count"] for e in entries),
                    "events_by_phase_at_onset": dict(phase_counts),
                }
            )
    return results


def aggregate_visibility(cases: list[dict]) -> list[dict]:
    result = []
    for stride in (5, 10):
        entries = [
            case["sampling_visibility"][f"every_{stride}_steps"]
            for case in cases if case["status"] == "completed"
        ]
        result.append(
            {
                "stride_steps": stride,
                "nominal_interval_s": 0.002 * stride,
                "reference_event_count": sum(e["reference_event_count"] for e in entries),
                "events_with_observed_sample": sum(
                    e["events_with_at_least_one_observed_sample"] for e in entries
                ),
                "transient_candidate_run_count": sum(e["transient_candidate_run_count"] for e in entries),
                "transient_runs_missed_by_regular_grid": sum(
                    e["transient_runs_missed_by_regular_grid"] for e in entries
                ),
            }
        )
    return result


def write_manifest(output_dir: Path) -> None:
    files = {
        str(path.relative_to(output_dir)).replace("\\", "/"): sha256_file(path)
        for path in sorted(output_dir.rglob("*"))
        if path.is_file() and path.name != "sha256_manifest.json"
    }
    write_json(output_dir / "sha256_manifest.json", {"algorithm": "sha256", "files": files})


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("pilot", "formal"), required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    if out.exists() and any(out.iterdir()):
        parser.error(f"refusing to overwrite nonempty output directory: {out}")
    run_dirty = git_dirty()  # Capture before this run creates untracked data files.
    out.mkdir(parents=True, exist_ok=True)
    start = local_now()
    run_head = git_head()
    position_rows = positions()
    specs = pilot_specs() if args.mode == "pilot" else formal_specs(position_rows)
    if args.mode == "formal" and len(specs) != 39:
        raise AssertionError("preregistered formal denominator must be 39")
    cases = []
    event_rows = []
    for number, spec in enumerate(specs, 1):
        case, events = run_one(out, spec, args.mode, run_head)
        cases.append(case)
        event_rows.extend(events)
        print(
            f"[{number:02d}/{len(specs):02d}] {case['case_id']}: "
            f"{case['status']} {case.get('outcome', case.get('error_type', ''))} "
            f"main_events={len(case.get('slip_proxy_events', []))}",
            flush=True,
        )
    if event_rows:
        write_csv(out / "sensitivity_events.csv", event_rows)
    completed = [case for case in cases if case["status"] == "completed"]
    report = {
        "schema_version": "w3.1",
        "mode": args.mode,
        "run_started_at": start,
        "run_completed_at": local_now(),
        "run_command": [sys.executable, *sys.argv],
        "preregistration_commit": "14f2759",
        "git_commit_at_run": run_head,
        "git_worktree_dirty_at_run": run_dirty,
        "python_version": platform.python_version(),
        "numpy_version": np.__version__,
        "mujoco_version": mujoco.__version__,
        "platform": platform.platform(),
        "timezone": "Asia/Shanghai",
        "master_seed": MASTER_SEED,
        "position_sample_method": "default_rng(seed), sequential x then y, np.round(...,6)",
        "position_samples": position_rows,
        "pad_slide_mu_levels": list(PAD_MUS),
        "nominal_physics_step_s": 0.002,
        "primary_label_config": asdict(SlipProxyConfig()),
        "sensitivity_speed_thresholds_m_s": list(SENSITIVITY_SPEEDS),
        "sensitivity_consecutive_steps": list(SENSITIVITY_WINDOWS),
        "source_sha256": {
            str(path.relative_to(ROOT)).replace("\\", "/"): sha256_file(path)
            for path in (
                MODEL_PATH,
                ROOT / "src/touch_before_failure/w2_pinch_lift.py",
                ROOT / "src/touch_before_failure/w3_contact.py",
                ROOT / "scripts/run_w3_suite.py",
                ROOT / "docs/w03_preregistration.md",
            )
        },
        "expected_case_count": len(specs),
        "completed_case_count": len(completed),
        "error_case_count": len(cases) - len(completed),
        "run_status": "complete" if len(completed) == len(specs) else "incomplete",
        "outcome_counts": dict(Counter(case["outcome"] for case in completed)),
        "main_slip_proxy_event_count": sum(len(case["slip_proxy_events"]) for case in completed),
        "main_cases_with_slip_proxy": sum(bool(case["slip_proxy_events"]) for case in completed),
        "sensitivity": aggregate_sensitivity(cases),
        "visibility_summary": aggregate_visibility(cases),
        "sensitivity_events_csv": "sensitivity_events.csv" if event_rows else None,
        "cases": cases,
        "limits": [
            "These 39 cases are a fixed condition matrix, not iid success-rate samples.",
            "SLIP_PROXY is a simulation kinematic proxy, not tactile ground truth or prediction.",
            "Offline onset is backfilled; causal confirmation requires the full window.",
            "No-contact frames are NOT_EVALUABLE, not stable negatives.",
        ],
    }
    write_json(out / "w3_suite.json", report)
    write_manifest(out)
    print(f"run_status={report['run_status']} completed={len(completed)}/{len(specs)}", flush=True)
    return 0 if report["run_status"] == "complete" else 1


if __name__ == "__main__":
    raise SystemExit(main())
