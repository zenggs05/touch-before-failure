"""Week 1 MuJoCo experiments: an actuated joint and a sliding rigid body.

Contact forces here are physics-engine proxy signals, not tactile sensor data.
"""

from __future__ import annotations

import csv
import json
import math
from collections.abc import Callable
from pathlib import Path
from typing import Literal

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = PROJECT_ROOT / "assets" / "mjcf"


def run_joint_motor(duration: float = 0.6, drive_force: float = 0.25) -> list[dict]:
    """Apply a motor force to a single slide joint and record its response."""
    if not math.isfinite(duration) or not math.isfinite(drive_force) or duration <= 0:
        raise ValueError("duration must be positive and drive_force must be finite")
    model = mujoco.MjModel.from_xml_path(str(MODEL_DIR / "joint_motor.xml"))
    data = mujoco.MjData(model)
    rows = []
    steps = round(duration / model.opt.timestep)
    if steps < 1:
        raise ValueError("duration must cover at least one simulation step")
    for step in range(steps):
        data.ctrl[0] = drive_force if data.time < duration / 2 else 0.0
        mujoco.mj_step(model, data)
        if step % 10 == 0 or step == steps - 1:
            mujoco.mj_forward(model, data)
            rows.append(
                {
                    "time_s": float(data.time),
                    "joint_position_m": float(data.qpos[0]),
                    "joint_velocity_m_s": float(data.qvel[0]),
                    "motor_force_n": float(data.actuator_force[0]),
                }
            )
    return rows


def run_joint_feedback(
    mode: Literal["position", "velocity"],
    target: float,
    duration: float = 0.8,
    sample_every: int = 10,
) -> list[dict]:
    """Control the same slide joint with a saturated proportional/PD motor law.

    The MJCF actuator is a *force* motor: position and velocity control here
    are Python feedback laws, not different actuator types or ideal servos.
    """
    if mode not in {"position", "velocity"}:
        raise ValueError("mode must be 'position' or 'velocity'")
    if (
        not math.isfinite(target)
        or not math.isfinite(duration)
        or duration <= 0
        or sample_every < 1
    ):
        raise ValueError("target must be finite; duration and sample_every must be positive")

    model = mujoco.MjModel.from_xml_path(str(MODEL_DIR / "joint_motor.xml"))
    data = mujoco.MjData(model)
    actuator_id = model.actuator("drive").id
    low, high = model.actuator_ctrlrange[actuator_id]
    rows = []
    steps = round(duration / model.opt.timestep)
    if steps < 1:
        raise ValueError("duration must cover at least one simulation step")
    for step in range(steps):
        position = float(data.qpos[0])
        velocity = float(data.qvel[0])
        if mode == "position":
            # Force command in N; gains have implicit N/m and N*s/m units.
            raw_control = 6.0 * (target - position) - 1.8 * velocity
        else:
            raw_control = 2.0 * (target - velocity)
        data.ctrl[actuator_id] = float(np.clip(raw_control, low, high))
        mujoco.mj_step(model, data)
        if step % sample_every != 0 and step != steps - 1:
            continue
        # Refresh derived quantities for the integrated, post-step state.
        mujoco.mj_forward(model, data)
        measured = float(data.qpos[0] if mode == "position" else data.qvel[0])
        rows.append(
            {
                "time_s": float(data.time),
                "mode": mode,
                "target": target,
                "measured": measured,
                "error": target - measured,
                "joint_position_m": float(data.qpos[0]),
                "joint_velocity_m_s": float(data.qvel[0]),
                "control_command_n": float(data.ctrl[actuator_id]),
                "motor_force_n": float(data.actuator_force[actuator_id]),
            }
        )
    return rows


def run_sliding_block(
    friction: float = 0.4,
    duration: float = 1.2,
    push_force: float = 1.2,
    push_start: float = 0.2,
    sample_every: int = 10,
    sample_callback: Callable[[mujoco.MjModel, mujoco.MjData], None] | None = None,
) -> tuple[list[dict], mujoco.MjModel, mujoco.MjData]:
    """Push a free block along the ground and record state and contact proxies.

    The block starts above the ground and first settles under gravity. Only
    afterwards is a world-frame horizontal force applied to its body.
    """
    if (
        not all(math.isfinite(value) for value in (friction, duration, push_force, push_start))
        or friction <= 0
        or duration <= 0
        or push_force < 0
        or not 0 <= push_start < duration
        or sample_every < 1
    ):
        raise ValueError("invalid friction, duration, push_force, or push_start")

    model = mujoco.MjModel.from_xml_path(str(MODEL_DIR / "sliding_block.xml"))
    data = mujoco.MjData(model)
    block_id = model.body("block").id
    block_geom_id = model.geom("block_geom").id
    ground_geom_id = model.geom("ground").id
    model.geom_friction[block_geom_id, 0] = friction

    rows = []
    steps = round(duration / model.opt.timestep)
    if steps < 1:
        raise ValueError("duration must cover at least one simulation step")
    for step in range(steps):
        data.xfrc_applied[block_id, 0] = push_force if data.time >= push_start else 0.0
        mujoco.mj_step(model, data)

        if step % sample_every != 0 and step != steps - 1:
            continue

        # mj_step integrates qpos/qvel after evaluating dynamics. Recompute
        # contacts/forces at the *same post-step time* as the recorded state.
        mujoco.mj_forward(model, data)

        normal_force = 0.0
        tangential_force = 0.0
        relevant_contacts = 0
        contact_distances = []
        for index in range(data.ncon):
            contact = data.contact[index]
            if {int(contact.geom1), int(contact.geom2)} != {block_geom_id, ground_geom_id}:
                continue
            wrench = np.zeros(6, dtype=np.float64)
            mujoco.mj_contactForce(model, data, index, wrench)
            # In each contact's local frame: x=normal, y/z=tangential.
            # Aggregate magnitudes, not signed vectors from different frames.
            normal_force += float(wrench[0])
            tangential_force += float(np.linalg.norm(wrench[1:3]))
            relevant_contacts += 1
            contact_distances.append(float(contact.dist))

        rows.append(
            {
                "time_s": float(data.time),
                "x_m": float(data.xpos[block_id, 0]),
                "z_m": float(data.xpos[block_id, 2]),
                "vx_m_s": float(data.qvel[0]),
                "vz_m_s": float(data.qvel[2]),
                "contact_count": relevant_contacts,
                "minimum_contact_distance_m": min(contact_distances, default=None),
                "normal_force_n": normal_force,
                "tangential_force_n": tangential_force,
                "applied_force_n": float(data.xfrc_applied[block_id, 0]),
                "friction_coefficient": friction,
            }
        )
        if sample_callback is not None:
            sample_callback(model, data)
    return rows, model, data


def write_csv(path: Path, rows: list[dict]) -> None:
    """Write a nonempty sequence of homogeneous records to CSV."""
    if not rows:
        raise ValueError("cannot write an empty experiment")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def write_json(path: Path, result: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def render_frame(path: Path, model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Save a simulation image if a local OpenGL context is available."""
    import imageio.v3 as iio

    path.parent.mkdir(parents=True, exist_ok=True)
    with mujoco.Renderer(model, height=480, width=640) as renderer:
        renderer.update_scene(data, camera="overview")
        iio.imwrite(path, renderer.render())
