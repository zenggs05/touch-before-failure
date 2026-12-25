"""Run the preregistered W2 PinchLift-v0 regression and perturbation suite.

Fixed starts are deliberately repeated deterministic regressions, not ten
independent random samples. All trajectories are actual MuJoCo states. Fault
injection cases are explicitly separate from the unchanged-model trials.
"""

from __future__ import annotations

import argparse
import hashlib
import platform
import xml.etree.ElementTree as ET
from dataclasses import asdict
from datetime import datetime
from pathlib import Path

import mujoco

from touch_before_failure.w1_simulation import write_csv, write_json
from touch_before_failure.w2_pinch_lift import (
    MODEL_PATH,
    Outcome,
    PinchLiftEnv,
    TaskConfig,
    run_unloaded_closure,
)

PROJECT_ROOT = Path(__file__).resolve().parents[1]

# Locked before the formal suite is run; do not select perturbations after
# seeing results. Units are metres, and every entry is retained in output.
PERTURBATION_MATRIX: tuple[tuple[str, tuple[float, float]], ...] = (
    ("x_plus_10mm", (0.010, 0.000)),
    ("x_minus_10mm", (-0.010, 0.000)),
    ("y_plus_5mm", (0.000, 0.005)),
    ("y_minus_5mm", (0.000, -0.005)),
    ("diag_plus_15_8mm", (0.015, 0.008)),
    ("diag_minus_15_8mm", (-0.015, -0.008)),
    ("diag_plus_25_15mm", (0.025, 0.015)),
    ("diag_minus_25_15mm", (-0.025, -0.015)),
)
SAMPLE_EVERY = 10  # 0.020 s nominal spacing, plus initial/transition/terminal rows


def lowered_palm_model() -> mujoco.MjModel:
    """Physical fault: palm is mounted 75 mm below its nominal local position."""
    root = ET.parse(MODEL_PATH).getroot()
    palm = next(geom for geom in root.findall(".//geom") if geom.get("name") == "palm")
    palm.set("pos", "0 0 -0.075")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def save_episode(
    output_dir: Path,
    env: PinchLiftEnv,
    name: str,
    xy: tuple[float, float] = (0.0, 0.0),
) -> tuple[list[dict], dict]:
    rows, summary = env.run_episode(object_xy=xy, sample_every=SAMPLE_EVERY)
    write_csv(output_dir / f"{name}.csv", rows)
    summary["case_id"] = name
    summary["trajectory_csv"] = f"{name}.csv"
    summary["terminal_reason"] = summary["stage_events"][-1]["reason"]
    summary["sampled_row_count"] = len(rows)
    return rows, summary


def plot_results(output_dir: Path, baseline: list[dict], episodes: list[dict]) -> list[str]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = [row["time_s"] for row in baseline]
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    axes[0].plot(t, [row["object_clearance_m"] for row in baseline], label="Object clearance")
    axes[0].plot(t, [row["lift_z_m"] for row in baseline], label="Gripper lift joint")
    axes[0].axhline(TaskConfig().lift_threshold_m, color="black", linestyle="--", label="Threshold")
    axes[0].set(ylabel="Height (m)")
    axes[0].legend(loc="upper left")

    axes[1].plot(t, [row["gripper_gap_m"] for row in baseline], label="Inner pad gap")
    axes[1].plot(t, [row["left_close_m"] for row in baseline], label="Left joint")
    axes[1].plot(t, [row["right_close_m"] for row in baseline], label="Right joint")
    axes[1].set(ylabel="Distance (m)")
    axes[1].legend(loc="upper right")

    axes[2].step(t, [row["left_contact"] for row in baseline], where="post", label="Left")
    axes[2].step(t, [row["right_contact"] for row in baseline], where="post", label="Right")
    axes[2].step(t, [row["table_contact"] for row in baseline], where="post", label="Table")
    axes[2].set(ylabel="Contact flag", ylim=(-0.1, 1.2))
    axes[2].legend(loc="upper right")

    axes[3].plot(t, [row["left_actuator_force_n"] for row in baseline], label="Left")
    axes[3].plot(t, [row["right_actuator_force_n"] for row in baseline], label="Right")
    axes[3].set(xlabel="Simulation time (s)", ylabel="Post-forward force (N)")
    axes[3].legend(loc="upper right")

    for event in episodes[0]["stage_events"]:
        if event["event"] == "ENTER" and event["time_s"] > 0:
            for ax in axes:
                ax.axvline(event["time_s"], color="gray", alpha=0.45, linestyle=":")
            axes[0].text(event["time_s"], 0.13, event["phase"], rotation=90, fontsize=8)
    fig.suptitle("PinchLift-v0 baseline trajectory (MuJoCo simulation)")
    fig.tight_layout()
    figure_name = "baseline_trajectory.png"
    fig.savefig(output_dir / figure_name, dpi=160)
    plt.close(fig)

    perturbations = [episode for episode in episodes if episode["group"] == "perturbation"]
    fig, ax = plt.subplots(figsize=(10, 5))
    if perturbations:
        labels = [episode["case_id"].replace("perturb_", "") for episode in perturbations]
        values = [episode["final_object_clearance_m"] for episode in perturbations]
        colors = [
            "tab:green" if episode["outcome"] == Outcome.SUCCESS else "tab:red"
            for episode in perturbations
        ]
        bars = ax.barh(labels, values, color=colors)
        for bar, episode, value in zip(bars, perturbations, values, strict=True):
            ax.text(
                max(value, 0.0) + 0.003,
                bar.get_y() + bar.get_height() / 2,
                f"{episode['outcome']}: {value:+.4f} m",
                va="center",
                fontsize=9,
            )
        ax.axvline(TaskConfig().lift_threshold_m, color="black", linestyle="--")
        ax.set(
            xlabel="Final object clearance above table (m)",
            title="Predeclared position perturbations",
            xlim=(-0.02, max(values) + 0.11),
        )
    else:
        ax.text(0.5, 0.5, "Skipped: fixed baseline acceptance failed", ha="center", va="center")
        ax.set_axis_off()
    fig.tight_layout()
    outcome_name = "perturbation_outcomes.png"
    fig.savefig(output_dir / outcome_name, dpi=160)
    plt.close(fig)
    return [figure_name, outcome_name]


def render_video(output_dir: Path, baseline_rows: list[dict], baseline_summary: dict) -> dict:
    """Replay baseline into actual MuJoCo frames and verify exact CSV agreement."""
    import imageio.v2 as iio

    env = PinchLiftEnv()
    frames = []
    times = []
    renderer = None

    def capture(model: mujoco.MjModel, data: mujoco.MjData, state: dict) -> None:
        nonlocal renderer
        if renderer is None:
            renderer = mujoco.Renderer(model, width=640, height=480)
        assert state["time_s"] == float(data.time)
        renderer.update_scene(data, camera="overview")
        frames.append(renderer.render().copy())
        times.append(state["time_s"])

    try:
        replay_rows, replay_summary = env.run_episode(
            sample_every=SAMPLE_EVERY, frame_callback=capture
        )
    finally:
        if renderer is not None:
            renderer.close()
    if replay_rows != baseline_rows or replay_summary["stage_events"] != baseline_summary["stage_events"]:
        raise RuntimeError("render replay differs from saved baseline trajectory")
    path = output_dir / "pinch_lift_baseline.mp4"
    iio.mimsave(path, frames, fps=50, codec="libx264", macro_block_size=16)
    iio.imwrite(output_dir / "first_frame.png", frames[0])
    iio.imwrite(output_dir / "last_sampled_frame.png", frames[-1])
    return {
        "file": path.name,
        "frame_count": len(frames),
        "frame_times_s": times,
        "first_frame_time_s": times[0],
        "last_frame_time_s": times[-1],
        "playback_fps": 50,
        "width_px": 640,
        "height_px": 480,
        "camera": "overview",
        "source_csv": baseline_summary["trajectory_csv"],
        "csv_replay_exactly_equal": True,
        "sampling_note": "Frames are post-step states at 10-step intervals; first frame is at 0.002 s.",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=PROJECT_ROOT / "artifacts" / "w02")
    parser.add_argument("--skip-video", action="store_true")
    args = parser.parse_args()
    output_dir = args.output_dir.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    unloaded = run_unloaded_closure()
    write_csv(output_dir / "unloaded_closure.csv", unloaded)
    env = PinchLiftEnv()
    baseline_rows = []
    episodes = []
    for trial in range(1, 11):
        rows, summary = save_episode(output_dir, env, f"fixed_{trial:02d}")
        summary["group"] = "fixed_deterministic_regression"
        episodes.append(summary)
        baseline_rows.append(rows)
    fixed_all_success = all(episode["outcome"] == Outcome.SUCCESS for episode in episodes)
    fixed_exact_replay = all(rows == baseline_rows[0] for rows in baseline_rows[1:])

    # Planned acceptance gate: do not claim perturbed tests if baseline failed.
    if fixed_all_success and fixed_exact_replay:
        for label, xy in PERTURBATION_MATRIX:
            _, summary = save_episode(output_dir, env, f"perturb_{label}", xy)
            summary["group"] = "perturbation"
            episodes.append(summary)

    for name, config in (
        ("fault_no_close", TaskConfig(grasp_target_m=0.0)),
        ("fault_no_lift", TaskConfig(lift_target_m=0.0)),
    ):
        _, summary = save_episode(output_dir, PinchLiftEnv(config=config), name)
        summary["group"] = "fault_injection"
        summary["config"] = asdict(config)
        episodes.append(summary)
    _, collision_summary = save_episode(
        output_dir, PinchLiftEnv(model=lowered_palm_model()), "fault_lowered_palm"
    )
    collision_summary["group"] = "fault_injection"
    collision_summary["geometry_change"] = "palm local z: 0 -> -0.075 m, before model compilation"
    episodes.append(collision_summary)

    figures = plot_results(output_dir, baseline_rows[0], episodes)
    m = env.model
    result = {
        "generated_at_local": datetime.now().astimezone().isoformat(),
        "environment": {
            "python_version": platform.python_version(),
            "platform": platform.platform(),
            "mujoco_version": mujoco.__version__,
            "model_source": str(MODEL_PATH.relative_to(PROJECT_ROOT)),
            "model_sha256": hashlib.sha256(MODEL_PATH.read_bytes()).hexdigest(),
            "timestep_s": float(m.opt.timestep),
            "gravity_m_s2": float(m.opt.gravity[2]),
            "object_mass_kg": float(m.body_mass[m.body("object").id]),
            "object_friction_slide": float(m.geom_friction[m.geom("object_geom").id, 0]),
            "pad_friction_slide": float(m.geom_friction[m.geom("left_pad").id, 0]),
            "table_friction_slide": float(m.geom_friction[m.geom("table").id, 0]),
        },
        "nominal_config": asdict(env.config),
        "unloaded_closure": {
            "trajectory_csv": "unloaded_closure.csv",
            "object_initial_x_m": 0.2,
            "duration_s": unloaded[-1]["time_s"],
            "initial_gap_m": unloaded[0]["gripper_gap_m"],
            "final_gap_m": unloaded[-1]["gripper_gap_m"],
            "final_left_close_m": unloaded[-1]["left_close_m"],
            "final_right_close_m": unloaded[-1]["right_close_m"],
            "any_object_contact": any(
                row["left_object_contact"] or row["right_object_contact"] for row in unloaded
            ),
            "any_unintended_collision": any(row["unintended_collision"] for row in unloaded),
        },
        "sampling": {
            "sample_every_steps": SAMPLE_EVERY,
            "post_step_mj_forward": True,
            "extra_rows": "initial, phase transitions, terminal",
            "actuator_force_definition": (
                "Instantaneous value recomputed by mj_forward at the logged post-step state "
                "and current ctrl; not the previous integration step's mean force."
            ),
        },
        "fixed_regression": {
            "trial_count": 10,
            "identical_initial_state_and_parameters": True,
            "not_independent_random_samples": True,
            "all_success": fixed_all_success,
            "all_recorded_rows_exactly_equal": fixed_exact_replay,
            "success_count": sum(e["outcome"] == Outcome.SUCCESS for e in episodes[:10]),
        },
        "perturbation_matrix_predeclared_m": [
            {"label": label, "object_xy_initial_m": list(xy)} for label, xy in PERTURBATION_MATRIX
        ],
        "perturbations_run_after_fixed_acceptance": fixed_all_success and fixed_exact_replay,
        "episodes": episodes,
        "figures": figures,
        "outputs": ["unloaded_closure.csv"]
        + [episode["trajectory_csv"] for episode in episodes]
        + figures,
    }
    if not args.skip_video:
        try:
            result["video"] = render_video(output_dir, baseline_rows[0], episodes[0])
            result["outputs"] += ["pinch_lift_baseline.mp4", "first_frame.png", "last_sampled_frame.png"]
        except (ImportError, RuntimeError, OSError, ValueError) as exc:
            result["video_error"] = f"{type(exc).__name__}: {exc}"
    write_json(output_dir / "w2_suite.json", result)
    print(f"W2 suite: {output_dir}")
    print(f"Fixed: {result['fixed_regression']}")
    print(f"Perturbation outcomes: {[(e['case_id'], e['outcome']) for e in episodes if e['group'] == 'perturbation']}")
    print(f"Fault outcomes: {[(e['case_id'], e['outcome']) for e in episodes if e['group'] == 'fault_injection']}")
    print(f"Video: {result.get('video', result.get('video_error', 'skipped'))}")
    return 0 if fixed_all_success and fixed_exact_replay and "video_error" not in result else 1


if __name__ == "__main__":
    raise SystemExit(main())
