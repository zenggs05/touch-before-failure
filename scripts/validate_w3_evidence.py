"""Independently audit a published W3 suite's files, labels and preregistered grid."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np

from touch_before_failure.w3_contact import SlipProxyConfig, scan_slip_proxy_runs

ROOT = Path(__file__).resolve().parents[1]
EXPECTED_MUS = (1.5, 0.6, 0.2)
EXPECTED_SPEEDS = (0.05, 0.10, 0.20)
EXPECTED_WINDOWS = (5, 10, 20)


def _load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _path_inside(base: Path, relative: str) -> Path:
    path = (base / relative).resolve()
    if not path.is_relative_to(base.resolve()):
        raise AssertionError(f"path escapes evidence directory: {relative}")
    if not path.is_file():
        raise AssertionError(f"missing evidence file: {relative}")
    return path


def _read_csv(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def _hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _source_matches_hash_across_newlines(path: Path, expected_hash: str) -> bool:
    """Accept only byte-exact or LF/CRLF-equivalent source across Git checkouts."""
    raw = path.read_bytes()
    normalized = raw.replace(b"\r\n", b"\n")
    candidates = (raw, normalized, normalized.replace(b"\n", b"\r\n"))
    return any(hashlib.sha256(candidate).hexdigest() == expected_hash for candidate in candidates)


def validate(base: Path) -> dict:
    suite = _load_json(base / "w3_suite.json")
    manifest = _load_json(base / "sha256_manifest.json")
    assert suite["mode"] == "formal"
    assert suite["run_status"] == "complete"
    assert suite["expected_case_count"] == suite["completed_case_count"] == 39
    assert suite["error_case_count"] == 0
    assert suite["git_worktree_dirty_at_run"] is False
    assert suite["master_seed"] == 20261225
    assert suite["nominal_physics_step_s"] == 0.002
    assert suite["primary_label_config"] == {
        "min_side_normal_force_n": 0.05,
        "speed_threshold_m_s": 0.1,
        "consecutive_steps": 10,
    }
    for relative, expected_hash in manifest["files"].items():
        assert _hash(_path_inside(base, relative)) == expected_hash, relative
    actual_files = {
        path.relative_to(base).as_posix()
        for path in base.rglob("*") if path.is_file() and path.name != "sha256_manifest.json"
    }
    # The run-time manifest is immutable. Post-run median derivation and the
    # validation narrative are separately identified supplemental artifacts.
    supplemental = {
        "derived_side_speed_median.csv",
        "derived_side_speed_median_provenance.json",
        "formal_console.txt",
        "validation_log.txt",
    }
    assert actual_files - set(manifest["files"]) <= supplemental
    assert set(manifest["files"]) <= actual_files
    for relative, expected_hash in suite["source_sha256"].items():
        source = _path_inside(ROOT, relative)
        assert _source_matches_hash_across_newlines(source, expected_hash), relative

    position_rows = suite["position_samples"]
    assert len(position_rows) == 13
    assert len({row["position_id"] for row in position_rows}) == 13
    rng = np.random.default_rng(20261225)
    for index, row in enumerate(position_rows[-4:], 1):
        assert row["position_id"] == f"seeded_{index:02d}"
        raw = [float(rng.uniform(-0.020, 0.020)), float(rng.uniform(-0.010, 0.010))]
        assert row["raw_draw_xy_m"] == raw
        assert row["applied_xy_m"] == [float(np.round(value, 6)) for value in raw]

    cases = suite["cases"]
    assert len(cases) == 39
    console_path = base / "formal_console.txt"
    if console_path.exists():
        console_lines = console_path.read_text(encoding="utf-8").splitlines()
        expected_lines = [
            f"[{index:02d}/39] {case['case_id']}: completed {case['outcome']} "
            f"main_events={len(case['slip_proxy_events'])}"
            for index, case in enumerate(cases, 1)
        ]
        expected_lines.append("run_status=complete completed=39/39")
        assert console_lines == expected_lines
    expected_cells = {(mu, row["position_id"]) for mu in EXPECTED_MUS for row in position_rows}
    actual_cells = {(case["pad_slide_mu_set"], case["position_id"]) for case in cases}
    assert actual_cells == expected_cells
    assert len(actual_cells) == len(cases)
    by_position = {row["position_id"]: row["applied_xy_m"] for row in position_rows}
    all_event_count = 0
    all_rows = 0
    all_point_rows = 0
    outcome_counts: Counter = Counter()
    for case in cases:
        assert case["status"] == "completed"
        assert case["object_xy_initial_m"] == by_position[case["position_id"]]
        assert case["effective_pad_object_slide_mu_observed"] == [case["pad_slide_mu_set"]]
        assert _load_json(_path_inside(base, case["metadata_json"])) == case
        steps = _read_csv(_path_inside(base, case["trajectory_csv"]))
        assert len(steps) == case["full_step_row_count"]
        assert steps[0]["step_index"] == "0" and float(steps[0]["time_s"]) == 0.0
        for index, row in enumerate(steps):
            assert int(row["step_index"]) == index
            assert row["episode_id"] == case["case_id"]
            assert math.isclose(float(row["time_s"]), index * 0.002, abs_tol=1e-9)
            label = row["label_state"]
            binary = row["slip_proxy_binary"]
            if label == "NOT_EVALUABLE":
                assert row["label_eligible"] == "0" and binary == ""
            elif label == "STABLE_CONTACT_PROXY":
                assert row["label_eligible"] == "1" and binary == "0"
            elif label == "TRANSIENT":
                assert row["label_eligible"] == "1" and binary == ""
            elif label == "SLIP_PROXY":
                assert row["label_eligible"] == "1" and binary == "1"
            else:
                raise AssertionError(f"unknown label {label}")
        assert dict(Counter(row["label_state"] for row in steps)) == case["label_counts"]
        assert steps[-1]["outcome"] == case["outcome"]
        assert math.isclose(float(steps[-1]["time_s"]), case["elapsed_simulation_s"], abs_tol=1e-9)
        points = _read_csv(_path_inside(base, case["contact_points_csv"]))
        assert len(points) == case["point_row_count"]
        for point in points:
            index = int(point["step_index"])
            assert point["episode_id"] == case["case_id"]
            assert point["side"] in ("left", "right")
            assert point["time_s"] == steps[index]["time_s"]
            assert float(point["effective_slide_mu"]) == case["pad_slide_mu_set"]
        mini_rows = [
            {
                "time_s": float(row["time_s"]),
                "command_phase": row["command_phase"],
                "bilateral_force_valid": int(row["bilateral_force_valid"]),
                "either_side_tangent_speed_weighted_max_m_s": (
                    float(row["either_side_tangent_speed_weighted_max_m_s"])
                    if row["either_side_tangent_speed_weighted_max_m_s"] else None
                ),
            }
            for row in steps
        ]
        for speed in EXPECTED_SPEEDS:
            for window in EXPECTED_WINDOWS:
                config = SlipProxyConfig(speed_threshold_m_s=speed, consecutive_steps=window)
                events, runs = scan_slip_proxy_runs(mini_rows, config)
                reported = next(
                    item for item in case["sensitivity"]
                    if item["speed_threshold_m_s"] == speed
                    and item["consecutive_steps"] == window
                )
                assert reported["event_count"] == len(events)
                assert reported["candidate_run_count"] == len(runs)
                if speed == 0.10 and window == 10:
                    assert len(events) == len(case["slip_proxy_events"])
                    for calculated, saved in zip(events, case["slip_proxy_events"], strict=True):
                        assert calculated["start_step_index"] == saved["start_step_index"]
                        assert calculated["end_step_index"] == saved["end_step_index"]
                        assert math.isclose(
                            calculated["causal_confirmation_time_s"],
                            saved["causal_confirmation_time_s"], abs_tol=1e-9
                        )
        all_event_count += len(case["slip_proxy_events"])
        all_rows += len(steps)
        all_point_rows += len(points)
        outcome_counts[case["outcome"]] += 1
    assert all_event_count == suite["main_slip_proxy_event_count"]
    assert dict(outcome_counts) == suite["outcome_counts"]
    assert len(suite["sensitivity"]) == 9
    main = next(
        item for item in suite["sensitivity"]
        if item["speed_threshold_m_s"] == 0.10 and item["consecutive_steps"] == 10
    )
    assert main["total_events"] == all_event_count
    derived_path = base / "derived_side_speed_median.csv"
    provenance_path = base / "derived_side_speed_median_provenance.json"
    derived_rows = 0
    if derived_path.exists() or provenance_path.exists():
        assert derived_path.is_file() and provenance_path.is_file()
        provenance = _load_json(provenance_path)
        assert provenance["not_a_new_simulation"] is True
        assert provenance["raw_files_modified"] is False
        assert provenance["label_or_threshold_modified"] is False
        assert provenance["output_sha256"] == _hash(derived_path)
        assert provenance["script_sha256"] == _hash(ROOT / "scripts/derive_w3_median_speed.py")
        for relative, expected_hash in provenance["source_sha256"].items():
            assert _hash(_path_inside(base, relative)) == expected_hash, relative
        derived_rows = len(_read_csv(derived_path))
        assert derived_rows == provenance["row_count"] == all_rows
        assert provenance["case_count"] == 39
    return {
        "status": "passed",
        "case_count": len(cases),
        "full_step_row_count": all_rows,
        "point_row_count": all_point_rows,
        "main_event_count": all_event_count,
        "outcome_counts": dict(outcome_counts),
        "manifest_file_count": len(manifest["files"]),
        "supplemental_files": sorted(actual_files - set(manifest["files"])),
        "derived_median_row_count": derived_rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-dir", type=Path, default=ROOT / "reports/data/w03")
    args = parser.parse_args()
    print(json.dumps(validate(args.input_dir.resolve()), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
