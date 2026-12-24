"""Run the first two reproducible MuJoCo checks and save evidence."""

from __future__ import annotations

import argparse
import platform
from pathlib import Path

import mujoco

PROJECT_ROOT = Path(__file__).resolve().parents[1]

from touch_before_failure.w1_simulation import (
    render_frame,
    run_joint_motor,
    run_sliding_block,
    write_csv,
    write_json,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "artifacts" / "w01")
    args = parser.parse_args()
    output_dir = args.output_dir.resolve()

    joint_rows = run_joint_motor()
    block_rows, block_model, _ = run_sliding_block()
    write_csv(output_dir / "joint_motor.csv", joint_rows)
    write_csv(output_dir / "sliding_block.csv", block_rows)

    render_error = None
    try:
        # Render while the block is still near the camera, not after it has
        # slid beyond the fixed overview camera's field of view.
        _, model, data = run_sliding_block(duration=0.25)
        render_frame(output_dir / "sliding_block.png", model, data)
    except (RuntimeError, ImportError, OSError) as exc:
        # Headless machines may not provide an OpenGL context. CSV remains valid.
        render_error = f"{type(exc).__name__}: {exc}"

    summary = {
        "python_version": platform.python_version(),
        "platform": platform.platform(),
        "mujoco_version": mujoco.__version__,
        "timestep_s": float(block_model.opt.timestep),
        "block_mass_kg": float(block_model.body_mass[block_model.body("block").id]),
        "friction_coefficient": 0.4,
        "push_force_n": 1.2,
        "push_start_s": 0.2,
        "duration_s": 1.2,
        "joint_final_position_m": joint_rows[-1]["joint_position_m"],
        "block_final_x_m": block_rows[-1]["x_m"],
        "block_contact_observed": any(row["contact_count"] > 0 for row in block_rows),
        "rendered_frame": render_error is None,
        "rendered_at_time_s": 0.25 if render_error is None else None,
        "render_error": render_error,
        "outputs": ["joint_motor.csv", "sliding_block.csv"]
        + (["sliding_block.png"] if render_error is None else []),
    }
    write_json(output_dir / "summary.json", summary)
    print(f"MuJoCo W1 smoke test complete: {output_dir}")
    print(f"Joint position: {summary['joint_final_position_m']:.4f} m")
    print(f"Block final x: {summary['block_final_x_m']:.4f} m")
    print(f"Ground contact observed: {summary['block_contact_observed']}")
    if render_error:
        print(f"Frame not rendered: {render_error}")
    return 0 if summary["block_contact_observed"] and joint_rows[-1]["joint_position_m"] > 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
