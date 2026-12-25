"""Fill a preregistered descriptive field from immutable W3 point-level CSV.

This is post-run *derived data*, not a new simulation or relabelling. The raw
full-step and contact-point trajectories remain byte-for-byte unchanged.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import statistics
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parents[1]


def _hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _rows(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def derive(input_dir: Path) -> dict:
    suite_path = input_dir / "w3_suite.json"
    suite = json.loads(suite_path.read_text(encoding="utf-8"))
    if suite["mode"] != "formal" or suite["completed_case_count"] != 39:
        raise ValueError("this derived table requires the completed formal 39-case suite")
    output_path = input_dir / "derived_side_speed_median.csv"
    provenance_path = input_dir / "derived_side_speed_median_provenance.json"
    if output_path.exists() or provenance_path.exists():
        raise FileExistsError("refusing to overwrite an existing derived table or provenance")
    output_rows: list[dict] = []
    source_hashes = {"w3_suite.json": _hash(suite_path)}
    for case in suite["cases"]:
        point_relative = case["contact_points_csv"]
        step_relative = case["trajectory_csv"]
        point_path = input_dir / point_relative
        step_path = input_dir / step_relative
        source_hashes[point_relative] = _hash(point_path)
        source_hashes[step_relative] = _hash(step_path)
        point_speeds: dict[tuple[int, str], list[float]] = {}
        for point in _rows(point_path):
            if int(point["efc_address"]) < 0 or float(point["force_normal_local_n"]) <= 0:
                continue
            key = (int(point["step_index"]), point["side"])
            point_speeds.setdefault(key, []).append(float(point["relative_tangent_speed_m_s"]))
        steps = _rows(step_path)
        for step in steps:
            index = int(step["step_index"])
            row = {
                "case_id": case["case_id"],
                "step_index": index,
                "time_s": step["time_s"],
            }
            for side in ("left", "right"):
                speeds = point_speeds.get((index, side), [])
                if len(speeds) != int(step[f"{side}_active_contact_count"]):
                    raise AssertionError(f"active-point count mismatch: {case['case_id']} {index} {side}")
                original_max = step[f"{side}_tangent_speed_max_m_s"]
                if speeds:
                    if not math.isclose(max(speeds), float(original_max), abs_tol=1e-9):
                        raise AssertionError(f"max-speed mismatch: {case['case_id']} {index} {side}")
                elif original_max != "":
                    raise AssertionError(f"no-point max-speed must be blank: {case['case_id']} {index} {side}")
                row[f"{side}_active_point_count"] = len(speeds)
                row[f"{side}_tangent_speed_median_m_s"] = (
                    statistics.median(speeds) if speeds else None
                )
            output_rows.append(row)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(output_rows[0]))
        writer.writeheader()
        writer.writerows(output_rows)
    result = {
        "created_at": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(timespec="seconds"),
        "purpose": "post-run descriptive median field promised in W3 preregistration",
        "not_a_new_simulation": True,
        "raw_files_modified": False,
        "label_or_threshold_modified": False,
        "method": "per-side median of relative_tangent_speed_m_s over efc_address>=0 and force_normal_local_n>0 points, blank when none",
        "row_count": len(output_rows),
        "case_count": len(suite["cases"]),
        "output_csv": output_path.name,
        "output_sha256": _hash(output_path),
        "source_sha256": source_hashes,
        "script_sha256": _hash(Path(__file__)),
    }
    provenance_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-dir", type=Path, default=ROOT / "reports/data/w03")
    args = parser.parse_args()
    result = derive(args.input_dir.resolve())
    print(
        f"derived {result['row_count']} full-step median rows over {result['case_count']} cases: "
        f"{result['output_csv']} sha256={result['output_sha256']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
