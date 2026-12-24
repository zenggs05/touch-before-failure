"""Week 1 MuJoCo experiments: an actuated joint and a sliding rigid body.

Contact forces here are physics-engine proxy signals, not tactile sensor data.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import mujoco
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = PROJECT_ROOT / "assets" / "mjcf"


def run_joint_motor(duration: float = 0.6, drive_force: float = 0.25) -> list[dict]:
    """Apply a motor force to a single slide joint and record its response."""
    if duration <= 0:
        raise ValueError("duration must be positive")
    model = mujoco.MjModel.from_xml_path(str(MODEL_DIR / "joint_motor.xml"))
    data = mujoco.MjData(model)
    rows = []
    steps = round(duration / model.opt.timestep)
    for step in range(steps):
        data.ctrl[0] = drive_force if data.time < duration / 2 else 0.0
        mujoco.mj_step(model, data)
        if step % 10 == 0 or step == steps - 1:
            rows.append(
                {
                    "time_s": float(data.time),
                    "joint_position_m": float(data.qpos[0]),
                    "joint_velocity_m_s": float(data.qvel[0]),
                    "motor_force_n": float(data.actuator_force[0]),
                }
            )
    return rows


def run_sliding_block(
    friction: float = 0.4,
    duration: float = 1.2,
    push_force: float = 1.2,
    push_start: float = 0.2,
) -> tuple[list[dict], mujoco.MjModel, mujoco.MjData]:
    """Push a free block along the ground and record state and contact proxies.

    The block starts above the ground and first settles under gravity. Only
    afterwards is a world-frame horizontal force applied to its body.
    """
    if friction <= 0 or duration <= 0 or push_force < 0 or not 0 <= push_start < duration:
        raise ValueError("invalid friction, duration, push_force, or push_start")

    model = mujoco.MjModel.from_xml_path(str(MODEL_DIR / "sliding_block.xml"))
    data = mujoco.MjData(model)
    block_id = model.body("block").id
    block_geom_id = model.geom("block_geom").id
    ground_geom_id = model.geom("ground").id
    model.geom_friction[block_geom_id, 0] = friction

    rows = []
    steps = round(duration / model.opt.timestep)
    for step in range(steps):
        data.xfrc_applied[block_id, 0] = push_force if data.time >= push_start else 0.0
        mujoco.mj_step(model, data)

        if step % 10 != 0 and step != steps - 1:
            continue

        normal_force = 0.0
        tangential_force = 0.0
        relevant_contacts = 0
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

        rows.append(
            {
                "time_s": float(data.time),
                "x_m": float(data.xpos[block_id, 0]),
                "z_m": float(data.xpos[block_id, 2]),
                "vx_m_s": float(data.qvel[0]),
                "contact_count": relevant_contacts,
                "normal_force_n": normal_force,
                "tangential_force_n": tangential_force,
                "applied_force_n": float(data.xfrc_applied[block_id, 0]),
                "friction_coefficient": friction,
            }
        )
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
