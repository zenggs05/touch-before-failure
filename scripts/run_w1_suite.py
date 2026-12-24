"""Run the expanded Week 1 MuJoCo control, impact, and replay experiments.

All CSV measurements come from the simulator. No real tactile sensor is used.
The trajectory columns and contact proxies are sampled after mj_step, then
mj_forward refreshes derived state so both refer to the same simulation time.
"""

from __future__ import annotations

import argparse
import platform
from datetime import datetime
from pathlib import Path

import mujoco

PROJECT_ROOT = Path(__file__).resolve().parents[1]

from touch_before_failure.w1_simulation import (
    run_joint_feedback,
    run_joint_motor,
    run_sliding_block,
    write_csv,
    write_json,
)


def plot_results(
    output_dir: Path, position_rows: list[dict], velocity_rows: list[dict], drop_rows: list[dict]
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(10, 3.5))
    for ax, rows, label, unit in (
        (axes[0], position_rows, "Position", "m"),
        (axes[1], velocity_rows, "Velocity", "m/s"),
    ):
        times = [row["time_s"] for row in rows]
        ax.plot(times, [row["measured"] for row in rows], label="measured")
        ax.axhline(rows[0]["target"], color="black", linestyle="--", label="target")
        ax.set(xlabel="Simulation time (s)", ylabel=f"{label} ({unit})")
        ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / "joint_feedback.png", dpi=160)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6, 3.5))
    times = [row["time_s"] for row in drop_rows]
    ax.plot(times, [row["z_m"] for row in drop_rows], color="tab:blue")
    ax.set(xlabel="Simulation time (s)", ylabel="Block center height (m)")
    force_ax = ax.twinx()
    force_ax.plot(times, [row["normal_force_n"] for row in drop_rows], color="tab:red")
    force_ax.set(ylabel="Contact normal-force proxy (N)")
    fig.tight_layout()
    fig.savefig(output_dir / "drop_contact.png", dpi=160)
    plt.close(fig)


def render_video(output_dir: Path) -> dict:
    """Render actual MuJoCo states at 25 fps, not interpolated or drawn frames."""
    import imageio.v2 as iio

    frames = []
    renderer = None

    def capture(model: mujoco.MjModel, data: mujoco.MjData) -> None:
        nonlocal renderer
        if renderer is None:
            renderer = mujoco.Renderer(model, height=480, width=640)
        renderer.update_scene(data, camera="overview")
        frames.append(renderer.render().copy())

    try:
        rows, _, _ = run_sliding_block(duration=0.8, sample_every=20, sample_callback=capture)
    finally:
        if renderer is not None:
            renderer.close()

    path = output_dir / "sliding_demo.mp4"
    iio.mimsave(path, frames, fps=25, codec="libx264", macro_block_size=16)
    return {
        "file": path.name,
        "frame_count": len(frames),
        "frame_times_s": [row["time_s"] for row in rows],
        "playback_fps": 25,
        "simulation_duration_s": 0.8,
        "friction_coefficient": 0.4,
        "push_force_n": 1.2,
        "push_start_s": 0.2,
        "source": "MuJoCo Renderer from post-step, mj_forward-refreshed states",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "artifacts" / "w01")
    parser.add_argument("--skip-video", action="store_true")
    args = parser.parse_args()
    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    motor_rows = run_joint_motor()
    position_rows = run_joint_feedback("position", target=0.15)
    velocity_rows = run_joint_feedback("velocity", target=0.2)
    drop_rows, drop_model, _ = run_sliding_block(duration=0.25, push_force=0.0, sample_every=1)
    replay_a, _, _ = run_sliding_block(friction=0.4)
    replay_b, _, _ = run_sliding_block(friction=0.4)
    replay_c, _, _ = run_sliding_block(friction=0.4)

    datasets = {
        "joint_motor.csv": motor_rows,
        "joint_position_control.csv": position_rows,
        "joint_velocity_control.csv": velocity_rows,
        "drop_contact.csv": drop_rows,
        "replay_1.csv": replay_a,
        "replay_2.csv": replay_b,
        "replay_3.csv": replay_c,
    }
    for name, rows in datasets.items():
        write_csv(output_dir / name, rows)
    plot_results(output_dir, position_rows, velocity_rows, drop_rows)

    contact_rows = [row for row in drop_rows if row["contact_count"] > 0]
    first_contact = contact_rows[0]
    pre_contact = drop_rows[drop_rows.index(first_contact) - 1]
    numeric_keys = (
        "time_s",
        "x_m",
        "z_m",
        "vx_m_s",
        "vz_m_s",
        "normal_force_n",
        "tangential_force_n",
    )
    max_replay_delta = max(
        abs(row_a[key] - row_b[key])
        for other in (replay_b, replay_c)
        for row_a, row_b in zip(replay_a, other, strict=True)
        for key in numeric_keys
    )
    result = {
        "generated_at_local": datetime.now().astimezone().isoformat(),
        "environment": {
            "python_version": platform.python_version(),
            "platform": platform.platform(),
            "mujoco_version": mujoco.__version__,
            "timestep_s": float(drop_model.opt.timestep),
            "block_mass_kg": float(drop_model.body_mass[drop_model.body("block").id]),
        },
        "sampling_convention": "mj_step then mj_forward; state and contact refer to post-step time",
        "joint_motor": {
            "drive_force_n": 0.25,
            "duration_s": 0.6,
            "final_position_m": motor_rows[-1]["joint_position_m"],
        },
        "position_control": {
            "target_m": 0.15,
            "duration_s": 0.8,
            "force_law": "clip(6*(target-qpos)-1.8*qvel, -1, 1)",
            "final_position_m": position_rows[-1]["joint_position_m"],
            "final_error_m": position_rows[-1]["error"],
        },
        "velocity_control": {
            "target_m_s": 0.2,
            "duration_s": 0.8,
            "force_law": "clip(2*(target-qvel), -1, 1)",
            "final_velocity_m_s": velocity_rows[-1]["joint_velocity_m_s"],
            "final_error_m_s": velocity_rows[-1]["error"],
        },
        "drop_contact": {
            "initial_center_height_m": 0.08,
            "box_half_height_m": 0.04,
            "push_force_n": 0,
            "duration_s": 0.25,
            "first_contact_time_s": first_contact["time_s"],
            "pre_contact_vertical_velocity_m_s": pre_contact["vz_m_s"],
            "first_contact_vertical_velocity_m_s": first_contact["vz_m_s"],
            "first_contact_distance_m": first_contact["minimum_contact_distance_m"],
            "first_contact_normal_force_proxy_n": first_contact["normal_force_n"],
            "final_center_height_m": drop_rows[-1]["z_m"],
        },
        "deterministic_replay": {
            "identical_initial_state_and_parameters": True,
            "trial_count": 3,
            "all_recorded_rows_exactly_equal": replay_a == replay_b == replay_c,
            "max_absolute_numeric_difference": max_replay_delta,
            "final_x_m": replay_a[-1]["x_m"],
            "not_statistical_replication": True,
        },
        "outputs": list(datasets) + ["joint_feedback.png", "drop_contact.png"],
    }
    if not args.skip_video:
        try:
            result["video"] = render_video(output_dir)
            result["outputs"].append(result["video"]["file"])
        except (ImportError, RuntimeError, OSError, ValueError) as exc:
            result["video_error"] = f"{type(exc).__name__}: {exc}"
    write_json(output_dir / "w1_suite.json", result)
    print(f"W1 suite complete: {output_dir}")
    print(f"Position final error: {position_rows[-1]['error']:.6f} m")
    print(f"Velocity final error: {velocity_rows[-1]['error']:.6f} m/s")
    print(f"First post-step contact: {first_contact['time_s']:.3f} s")
    print(f"Replay max absolute delta: {max_replay_delta:.1e}")
    print(f"Video: {result.get('video', result.get('video_error', 'skipped'))}")
    return 0 if result["deterministic_replay"]["all_recorded_rows_exactly_equal"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
