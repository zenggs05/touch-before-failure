"""Week 3 contact-point signals and explicitly limited slip *proxy* labels.

All samples are MuJoCo post-step states at the physics time step. The velocity
oracle is the relative rigid-body velocity at the *same world contact point*,
not a tactile sensor or a ground-truth incipient-slip measurement.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass
from itertools import pairwise

import mujoco
import numpy as np

from touch_before_failure.w2_pinch_lift import MODEL_PATH, Phase, PinchLiftEnv, TaskConfig


@dataclass(frozen=True)
class SlipProxyConfig:
    min_side_normal_force_n: float = 0.05
    speed_threshold_m_s: float = 0.10
    consecutive_steps: int = 10

    def __post_init__(self) -> None:
        if not math.isfinite(self.min_side_normal_force_n) or self.min_side_normal_force_n <= 0:
            raise ValueError("min_side_normal_force_n must be positive and finite")
        if not math.isfinite(self.speed_threshold_m_s) or self.speed_threshold_m_s <= 0:
            raise ValueError("speed_threshold_m_s must be positive and finite")
        if type(self.consecutive_steps) is not int or self.consecutive_steps < 1:
            raise ValueError("consecutive_steps must be a positive integer")


def _world_point_velocity(
    model: mujoco.MjModel, data: mujoco.MjData, point_world: np.ndarray, body_id: int
) -> np.ndarray:
    jacp = np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jacp, None, point_world, body_id)
    return jacp @ data.qvel


def extract_pad_object_contacts(
    model: mujoco.MjModel, data: mujoco.MjData, geoms: dict[str, int]
) -> list[dict]:
    """Return one record per current named pad/object contact.

    Contact indices are meaningful only in this single MjData state. Normal
    and tangential force components remain in MuJoCo's *contact-local* frame;
    the normal and relative velocities are expressed in world coordinates.
    """
    pads = {"left": geoms["left_pad"], "right": geoms["right_pad"]}
    object_geom = geoms["object_geom"]
    rows: list[dict] = []
    for index in range(data.ncon):
        contact = data.contact[index]
        geom_ids = [int(contact.geom[0]), int(contact.geom[1])]
        side = next(
            (name for name, pad_id in pads.items() if {pad_id, object_geom} == set(geom_ids)),
            None,
        )
        if side is None:
            continue
        frame = np.asarray(contact.frame).reshape(3, 3)
        normal = frame[0].astype(float)
        normal /= np.linalg.norm(normal)
        point = np.asarray(contact.pos).astype(float)
        pad_body = int(model.geom_bodyid[pads[side]])
        object_body = int(model.geom_bodyid[object_geom])
        object_minus_pad = _world_point_velocity(model, data, point, object_body) - (
            _world_point_velocity(model, data, point, pad_body)
        )
        normal_speed = float(object_minus_pad @ normal)
        tangent_velocity = object_minus_pad - normal_speed * normal
        local_force = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, local_force)
        rows.append(
            {
                "side": side,
                "contact_index_this_step": index,
                "geom_0": geom_ids[0],
                "geom_1": geom_ids[1],
                "efc_address": int(contact.efc_address),
                "contact_dist_m": float(contact.dist),
                "contact_x_world_m": float(point[0]),
                "contact_y_world_m": float(point[1]),
                "contact_z_world_m": float(point[2]),
                "normal_x_world": float(normal[0]),
                "normal_y_world": float(normal[1]),
                "normal_z_world": float(normal[2]),
                "tangent_1_x_world": float(frame[1, 0]),
                "tangent_1_y_world": float(frame[1, 1]),
                "tangent_1_z_world": float(frame[1, 2]),
                "tangent_2_x_world": float(frame[2, 0]),
                "tangent_2_y_world": float(frame[2, 1]),
                "tangent_2_z_world": float(frame[2, 2]),
                "effective_slide_mu": float(contact.friction[0]),
                "effective_friction_1": float(contact.friction[1]),
                "effective_friction_2": float(contact.friction[2]),
                "effective_friction_3": float(contact.friction[3]),
                "effective_friction_4": float(contact.friction[4]),
                "force_normal_local_n": float(local_force[0]),
                "force_tangent_1_local_n": float(local_force[1]),
                "force_tangent_2_local_n": float(local_force[2]),
                "force_tangent_norm_n": float(np.linalg.norm(local_force[1:3])),
                "torque_normal_local_nm": float(local_force[3]),
                "torque_tangent_1_local_nm": float(local_force[4]),
                "torque_tangent_2_local_nm": float(local_force[5]),
                "object_minus_pad_vx_world_m_s": float(object_minus_pad[0]),
                "object_minus_pad_vy_world_m_s": float(object_minus_pad[1]),
                "object_minus_pad_vz_world_m_s": float(object_minus_pad[2]),
                "relative_normal_speed_m_s": normal_speed,
                "relative_tangent_vx_world_m_s": float(tangent_velocity[0]),
                "relative_tangent_vy_world_m_s": float(tangent_velocity[1]),
                "relative_tangent_vz_world_m_s": float(tangent_velocity[2]),
                "relative_tangent_speed_m_s": float(np.linalg.norm(tangent_velocity)),
            }
        )
    return rows


def aggregate_pad_contacts(points: list[dict], min_force_n: float) -> dict:
    """Aggregate positive normal-force contacts per side without summing signed tangents."""
    if min_force_n <= 0 or not math.isfinite(min_force_n):
        raise ValueError("min_force_n must be positive and finite")
    result: dict = {}
    for side in ("left", "right"):
        side_points = [point for point in points if point["side"] == side]
        active = [
            point
            for point in side_points
            if point["efc_address"] >= 0 and point["force_normal_local_n"] > 0
        ]
        normal_sum = sum(point["force_normal_local_n"] for point in active)
        tangent_norm_sum = sum(point["force_tangent_norm_n"] for point in active)
        weighted_speed = (
            sum(
                point["force_normal_local_n"] * point["relative_tangent_speed_m_s"]
                for point in active
            )
            / normal_sum
            if normal_sum > 0
            else None
        )
        weighted_vertical_tangent = (
            sum(
                point["force_normal_local_n"] * point["relative_tangent_vz_world_m_s"]
                for point in active
            )
            / normal_sum
            if normal_sum > 0
            else None
        )
        mus = [point["effective_slide_mu"] for point in side_points]
        result.update(
            {
                f"{side}_contact_count": len(side_points),
                f"{side}_active_contact_count": len(active),
                f"{side}_normal_force_sum_n": normal_sum,
                f"{side}_tangent_force_norm_sum_n": tangent_norm_sum,
                f"{side}_tangent_speed_weighted_m_s": weighted_speed,
                f"{side}_tangent_vz_weighted_m_s": weighted_vertical_tangent,
                f"{side}_tangent_speed_max_m_s": (
                    max(point["relative_tangent_speed_m_s"] for point in active)
                    if active
                    else None
                ),
                f"{side}_effective_slide_mu_min": min(mus) if mus else None,
                f"{side}_effective_slide_mu_max": max(mus) if mus else None,
            }
        )
    result["bilateral_force_valid"] = int(
        result["left_normal_force_sum_n"] >= min_force_n
        and result["right_normal_force_sum_n"] >= min_force_n
    )
    speeds = [
        result[f"{side}_tangent_speed_weighted_m_s"]
        for side in ("left", "right")
        if result[f"{side}_tangent_speed_weighted_m_s"] is not None
    ]
    result["either_side_tangent_speed_weighted_max_m_s"] = max(speeds) if speeds else None
    return result


class SlipProxyTracker:
    """Causal confirmation; high-speed prefixes are *unknown*, not stable negatives."""

    def __init__(self, config: SlipProxyConfig) -> None:
        self.config = config
        self.high_speed_run_steps = 0
        self.first_confirmed_time_s: float | None = None

    def update(self, time_s: float, command_phase: str, aggregate: dict) -> tuple[str, int | None]:
        if command_phase not in (Phase.LIFT_OBJECT, Phase.HOLD_OBJECT):
            self.high_speed_run_steps = 0
            return "NOT_EVALUABLE", None
        if not aggregate["bilateral_force_valid"]:
            self.high_speed_run_steps = 0
            return "NOT_EVALUABLE", None
        speed = aggregate["either_side_tangent_speed_weighted_max_m_s"]
        if speed is None:
            raise AssertionError("bilateral force must have a measured relative speed")
        if speed >= self.config.speed_threshold_m_s:
            self.high_speed_run_steps += 1
            if self.high_speed_run_steps >= self.config.consecutive_steps:
                if self.first_confirmed_time_s is None:
                    self.first_confirmed_time_s = time_s
                return "SLIP_PROXY", 1
            return "PENDING_CANDIDATE", None
        self.high_speed_run_steps = 0
        return "STABLE_CONTACT_PROXY", 0


def scan_slip_proxy_runs(step_rows: list[dict], config: SlipProxyConfig) -> tuple[list[dict], list[dict]]:
    """Find full-resolution candidate runs, without treating separation as a negative.

    Returns confirmed event dictionaries and *all* candidate runs. Confirmed
    onset is retrospective; the confirmation timestamp is the earliest causal
    detection under the predeclared K-step rule.
    """
    runs: list[dict] = []
    start: int | None = None
    for index in range(len(step_rows) + 1):
        row = step_rows[index] if index < len(step_rows) else None
        candidate = bool(
            row is not None
            and row["command_phase"] in (Phase.LIFT_OBJECT, Phase.HOLD_OBJECT)
            and row["bilateral_force_valid"]
            and row["either_side_tangent_speed_weighted_max_m_s"] is not None
            and row["either_side_tangent_speed_weighted_max_m_s"] >= config.speed_threshold_m_s
        )
        if candidate and start is None:
            start = index
        if not candidate and start is not None:
            end = index - 1
            count = end - start + 1
            run = {
                "start_step_index": start,
                "end_step_index": end,
                "sample_count": count,
                "onset_time_s": step_rows[start]["time_s"],
                "end_time_s": step_rows[end]["time_s"],
                "phase_at_onset": step_rows[start]["command_phase"],
                "confirmed": count >= config.consecutive_steps,
                "causal_confirmation_time_s": (
                    step_rows[start + config.consecutive_steps - 1]["time_s"]
                    if count >= config.consecutive_steps
                    else None
                ),
            }
            runs.append(run)
            start = None
    return [run for run in runs if run["confirmed"]], runs


def run_contact_episode(
    episode_id: str,
    object_xy: tuple[float, float],
    pad_slide_mu: float,
    label_config: SlipProxyConfig,
    *,
    task_config: TaskConfig | None = None,
    object_slide_mu_override: float | None = None,
    max_steps: int = 2500,
    include_point_rows: bool = False,
) -> tuple[list[dict], list[dict], dict]:
    """Run W2's unchanged controller and collect every 2-ms post-step state."""
    if not math.isfinite(pad_slide_mu) or pad_slide_mu <= 0:
        raise ValueError("pad_slide_mu must be positive and finite")
    if object_slide_mu_override is not None and (
        not math.isfinite(object_slide_mu_override) or object_slide_mu_override <= 0
    ):
        raise ValueError("object_slide_mu_override must be positive and finite")
    if max_steps < 1:
        raise ValueError("max_steps must be positive")
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    geoms = {
        name: int(model.geom(name).id)
        for name in ("left_pad", "right_pad", "object_geom")
    }
    for name in ("left_pad", "right_pad"):
        model.geom_friction[geoms[name], 0] = pad_slide_mu
    if object_slide_mu_override is not None:
        model.geom_friction[geoms["object_geom"], 0] = object_slide_mu_override
    env = PinchLiftEnv(config=task_config, model=model)
    snapshots: list[tuple[dict, list[dict]]] = []

    def capture(model_: mujoco.MjModel, data_: mujoco.MjData, state: dict) -> None:
        points = extract_pad_object_contacts(model_, data_, env.geoms)
        aggregate = aggregate_pad_contacts(points, label_config.min_side_normal_force_n)
        snapshots.append((aggregate, points))

    w2_rows, w2_summary = env.run_episode(
        object_xy=object_xy, max_steps=max_steps, sample_every=1, frame_callback=capture
    )
    if len(snapshots) != len(w2_rows) - 1:
        raise AssertionError("one W3 contact snapshot is required for every W2 physics step")
    tracker = SlipProxyTracker(label_config)
    empty = aggregate_pad_contacts([], label_config.min_side_normal_force_n)
    step_rows: list[dict] = []
    point_rows: list[dict] = []
    bilateral_force_validity_loss_times_s: list[float] = []
    bilateral_geometric_contact_loss_times_s: list[float] = []
    first_table_recontact_s: float | None = None
    had_bilateral_force = False
    had_bilateral_geometry = False
    observed_table_contact = False
    departed_table = False
    previous_table_contact = False
    for step_index, (state, (aggregate, points)) in enumerate(
        zip(w2_rows, [(empty, [])] + snapshots, strict=True)
    ):
        online_label, online_binary = tracker.update(
            state["time_s"], state["command_phase"], aggregate
        )
        in_lift_hold = state["command_phase"] in (Phase.LIFT_OBJECT, Phase.HOLD_OBJECT)
        bilateral = bool(aggregate["bilateral_force_valid"])
        bilateral_geometry = bool(
            aggregate["left_contact_count"] and aggregate["right_contact_count"]
        )
        eligible = int(in_lift_hold and bilateral)
        speed = aggregate["either_side_tangent_speed_weighted_max_m_s"]
        candidate = int(eligible and speed is not None and speed >= label_config.speed_threshold_m_s)
        force_validity_loss = int(in_lift_hold and had_bilateral_force and not bilateral)
        geometric_contact_loss = int(
            in_lift_hold and had_bilateral_geometry and not bilateral_geometry
        )
        if force_validity_loss:
            bilateral_force_validity_loss_times_s.append(state["time_s"])
        if geometric_contact_loss:
            bilateral_geometric_contact_loss_times_s.append(state["time_s"])
        had_bilateral_force = bilateral if in_lift_hold else False
        had_bilateral_geometry = bilateral_geometry if in_lift_hold else False
        table_contact = bool(state["table_contact"])
        if table_contact:
            observed_table_contact = True
        elif observed_table_contact:
            departed_table = True
        table_recontact = int(
            in_lift_hold and departed_table and table_contact and not previous_table_contact
        )
        if table_recontact and first_table_recontact_s is None:
            first_table_recontact_s = state["time_s"]
        previous_table_contact = table_contact
        step_rows.append(
            {
                "episode_id": episode_id,
                "step_index": step_index,
                **state,
                **aggregate,
                "high_speed_run_steps": tracker.high_speed_run_steps,
                "label_eligible": eligible,
                "high_speed_candidate": candidate,
                "geometric_bilateral_contact": int(bilateral_geometry),
                "online_label_state": online_label,
                "online_confirmed_binary": online_binary,
                "label_state": "NOT_EVALUABLE",  # replaced by the offline run audit below
                "slip_proxy_binary": None,
                "bilateral_force_validity_loss_event": force_validity_loss,
                "bilateral_geometric_contact_loss_event": geometric_contact_loss,
                "table_recontact_after_departure_event": table_recontact,
            }
        )
        if include_point_rows:
            point_rows.extend(
                {"episode_id": episode_id, "step_index": step_index, "time_s": state["time_s"], **point}
                for point in points
            )
    if any(b["time_s"] <= a["time_s"] for a, b in pairwise(step_rows)):
        raise AssertionError("full-step time must strictly increase")
    if step_rows[-1]["outcome"] != w2_summary["outcome"]:
        raise AssertionError("W3 terminal row differs from W2 task summary")
    events, candidate_runs = scan_slip_proxy_runs(step_rows, label_config)
    for row in step_rows:
        if not row["label_eligible"]:
            row["label_state"] = "NOT_EVALUABLE"
        elif row["high_speed_candidate"]:
            row["label_state"] = "TRANSIENT"
        else:
            row["label_state"] = "STABLE_CONTACT_PROXY"
            row["slip_proxy_binary"] = 0
    for event in events:
        for row in step_rows[event["start_step_index"] : event["end_step_index"] + 1]:
            row["label_state"] = "SLIP_PROXY"
            row["slip_proxy_binary"] = 1
    counts = Counter(row["label_state"] for row in step_rows)
    effective_mu = sorted(
        {
            round(point["effective_slide_mu"], 9)
            for _, points in snapshots
            for point in points
        }
    )
    return step_rows, point_rows, {
        "episode_id": episode_id,
        "object_xy_initial_m": list(object_xy),
        "pad_slide_mu_set": pad_slide_mu,
        "object_slide_mu_override": object_slide_mu_override,
        "effective_pad_object_slide_mu_observed": effective_mu,
        "outcome": w2_summary["outcome"],
        "terminal_reason": w2_summary["stage_events"][-1]["reason"],
        "elapsed_simulation_s": w2_summary["elapsed_simulation_s"],
        "stage_events": w2_summary["stage_events"],
        "full_step_row_count": len(step_rows),
        "point_row_count": sum(len(points) for _, points in snapshots),
        "label_counts": dict(counts),
        "slip_proxy_events": events,
        "candidate_run_count": len(candidate_runs),
        "first_slip_proxy_onset_time_s": events[0]["onset_time_s"] if events else None,
        "first_confirmed_slip_proxy_time_s": tracker.first_confirmed_time_s,
        "bilateral_force_validity_loss_count": len(bilateral_force_validity_loss_times_s),
        "bilateral_force_validity_loss_times_s": bilateral_force_validity_loss_times_s,
        "first_bilateral_force_validity_loss_time_s": (
            bilateral_force_validity_loss_times_s[0]
            if bilateral_force_validity_loss_times_s
            else None
        ),
        "bilateral_geometric_contact_loss_count": len(bilateral_geometric_contact_loss_times_s),
        "bilateral_geometric_contact_loss_times_s": bilateral_geometric_contact_loss_times_s,
        "first_bilateral_geometric_contact_loss_time_s": (
            bilateral_geometric_contact_loss_times_s[0]
            if bilateral_geometric_contact_loss_times_s
            else None
        ),
        "first_table_recontact_after_departure_time_s": first_table_recontact_s,
        "max_either_side_tangent_speed_weighted_m_s": max(
            (
                row["either_side_tangent_speed_weighted_max_m_s"] or 0.0
                for row in step_rows
            ),
            default=0.0,
        ),
        "task_config": (task_config or TaskConfig()).__dict__,
    }


def downsample_event_visibility(
    step_rows: list[dict], events: list[dict], stride_steps: int
) -> dict:
    """Ask whether lower-rate observation *sees* a 2-ms reference event.

    A single low-rate sample in an event window is visibility only; it does
    not independently prove the original K-step persistence rule.
    """
    if type(stride_steps) is not int or stride_steps < 1:
        raise ValueError("stride_steps must be a positive integer")
    if len(step_rows) < 2:
        raise ValueError("step_rows must contain at least two full-resolution samples")
    sampled = step_rows[::stride_steps]
    visibility = []
    for event in events:
        observed = next(
            (
                row["time_s"]
                for row in sampled
                if event["onset_time_s"] <= row["time_s"] <= event["end_time_s"]
            ),
            None,
        )
        visibility.append(
            {
                "onset_time_s": event["onset_time_s"],
                "observed": observed is not None,
                "first_visible_time_s": observed,
                "visible_delay_from_onset_s": (
                    observed - event["onset_time_s"] if observed is not None else None
                ),
            }
        )
    return {
        "stride_steps": stride_steps,
        "nominal_interval_s": float(step_rows[1]["time_s"] - step_rows[0]["time_s"])
        * stride_steps,
        "sampled_row_count": len(sampled),
        "reference_event_count": len(events),
        "events_with_at_least_one_observed_sample": sum(row["observed"] for row in visibility),
        "visibility": visibility,
    }
