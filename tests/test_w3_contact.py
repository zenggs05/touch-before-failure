"""Checks for the W3 contact-point oracle and explicitly limited slip proxy."""

from __future__ import annotations

from itertools import pairwise

import mujoco
import numpy as np
import pytest

from touch_before_failure.w2_pinch_lift import MODEL_PATH, Phase, PinchLiftEnv
from touch_before_failure.w3_contact import (
    SlipProxyConfig,
    SlipProxyTracker,
    aggregate_pad_contacts,
    downsample_event_visibility,
    extract_pad_object_contacts,
    run_contact_episode,
    scan_slip_proxy_runs,
)


def _point(side: str, force_n: float, speed_m_s: float) -> dict:
    return {
        "side": side,
        "efc_address": 0,
        "force_normal_local_n": force_n,
        "force_tangent_norm_n": 0.01,
        "relative_tangent_speed_m_s": speed_m_s,
        "relative_tangent_vz_world_m_s": speed_m_s,
        "effective_slide_mu": 1.5,
    }


def _aggregate(force_n: float = 0.1, speed_m_s: float = 0.2) -> dict:
    return aggregate_pad_contacts(
        [_point("left", force_n, speed_m_s), _point("right", force_n, speed_m_s)],
        min_force_n=0.05,
    )


def _step(index: int, *, force_valid: int = 1, speed_m_s: float = 0.2,
          phase: str = Phase.LIFT_OBJECT) -> dict:
    return {
        "time_s": 0.002 * index,
        "command_phase": phase,
        "bilateral_force_valid": force_valid,
        "either_side_tangent_speed_weighted_max_m_s": speed_m_s,
    }


def test_config_and_aggregation_force_gate() -> None:
    for kwargs in (
        {"min_side_normal_force_n": 0.0},
        {"speed_threshold_m_s": float("nan")},
        {"consecutive_steps": 0},
        {"consecutive_steps": True},
        {"consecutive_steps": 2.5},
    ):
        with pytest.raises(ValueError):
            SlipProxyConfig(**kwargs)

    no_points = aggregate_pad_contacts([], min_force_n=0.05)
    assert no_points["bilateral_force_valid"] == 0
    assert no_points["left_tangent_speed_weighted_m_s"] is None
    assert no_points["either_side_tangent_speed_weighted_max_m_s"] is None

    low_left = aggregate_pad_contacts(
        [_point("left", 0.049, 0.2), _point("right", 0.1, 0.2)], 0.05
    )
    assert low_left["bilateral_force_valid"] == 0
    at_gate = _aggregate(force_n=0.05)
    assert at_gate["bilateral_force_valid"] == 1

    # Solver-inactive and zero-force geometry overlaps must not count as active force.
    inactive = _point("left", 100.0, 0.2)
    inactive["efc_address"] = -1
    overlap = aggregate_pad_contacts([inactive, _point("right", 0.1, 0.2)], 0.05)
    assert overlap["left_contact_count"] == 1
    assert overlap["left_active_contact_count"] == 0
    assert overlap["bilateral_force_valid"] == 0


def test_tracker_stage_no_contact_and_run_breaks() -> None:
    config = SlipProxyConfig(consecutive_steps=10, speed_threshold_m_s=0.1)
    tracker = SlipProxyTracker(config)
    high = _aggregate(speed_m_s=0.2)
    low = _aggregate(speed_m_s=0.05)
    missing = aggregate_pad_contacts([], config.min_side_normal_force_n)

    # Contact while closing is intentionally outside the W3 primary label domain.
    assert tracker.update(0.002, Phase.CLOSE_GRIPPER, high) == ("NOT_EVALUABLE", None)
    for index in range(1, 10):
        assert tracker.update(index * 0.002, Phase.LIFT_OBJECT, high) == (
            "PENDING_CANDIDATE", None
        )
    assert tracker.high_speed_run_steps == 9
    assert tracker.first_confirmed_time_s is None

    # A contact-force dropout resets the window; it is not a stable negative.
    assert tracker.update(0.020, Phase.LIFT_OBJECT, missing) == ("NOT_EVALUABLE", None)
    assert tracker.high_speed_run_steps == 0
    assert tracker.update(0.022, Phase.LIFT_OBJECT, high) == ("PENDING_CANDIDATE", None)
    assert tracker.high_speed_run_steps == 1
    assert tracker.update(0.024, Phase.LIFT_OBJECT, low) == ("STABLE_CONTACT_PROXY", 0)
    assert tracker.high_speed_run_steps == 0

    for index in range(10):
        state, binary = tracker.update(0.030 + 0.002 * index, Phase.HOLD_OBJECT, high)
        if index < 9:
            assert (state, binary) == ("PENDING_CANDIDATE", None)
        else:
            assert (state, binary) == ("SLIP_PROXY", 1)
    assert tracker.first_confirmed_time_s == pytest.approx(0.048)
    assert tracker.update(0.050, Phase.HOLD_OBJECT, high) == ("SLIP_PROXY", 1)
    assert tracker.first_confirmed_time_s == pytest.approx(0.048)

    # Leaving lift/hold resets the prefix even if the contact speed stays high.
    assert tracker.update(0.052, Phase.APPROACH, high) == ("NOT_EVALUABLE", None)
    assert tracker.high_speed_run_steps == 0


def test_offline_nine_vs_ten_step_onset_and_causal_confirmation() -> None:
    config = SlipProxyConfig(consecutive_steps=10, speed_threshold_m_s=0.1)
    rows = [_step(i) for i in range(9)]
    events, runs = scan_slip_proxy_runs(rows, config)
    assert events == []
    assert len(runs) == 1
    assert runs[0]["sample_count"] == 9
    assert runs[0]["confirmed"] is False
    assert runs[0]["causal_confirmation_time_s"] is None

    rows.append(_step(9))
    events, runs = scan_slip_proxy_runs(rows, config)
    assert len(events) == len(runs) == 1
    assert events[0]["start_step_index"] == 0
    assert events[0]["end_step_index"] == 9
    assert events[0]["onset_time_s"] == pytest.approx(0.0)
    assert events[0]["causal_confirmation_time_s"] == pytest.approx(0.018)

    rows.extend([_step(10, force_valid=0), *[_step(i) for i in range(11, 20)]])
    events, runs = scan_slip_proxy_runs(rows, config)
    assert len(events) == 1
    assert [run["sample_count"] for run in runs] == [10, 9]
    rows.append(_step(20))
    events, runs = scan_slip_proxy_runs(rows, config)
    assert len(events) == 2
    assert events[1]["onset_time_s"] == pytest.approx(0.022)
    assert events[1]["causal_confirmation_time_s"] == pytest.approx(0.040)


def test_downsampling_visibility_is_not_persistence_relabeling() -> None:
    config = SlipProxyConfig(consecutive_steps=10)
    rows = [_step(i, speed_m_s=0.0) for i in range(31)]
    for index in range(1, 11):
        rows[index]["either_side_tangent_speed_weighted_max_m_s"] = 0.2
    events, _ = scan_slip_proxy_runs(rows, config)
    assert len(events) == 1
    visible = downsample_event_visibility(rows, events, stride_steps=5)
    assert visible["events_with_at_least_one_observed_sample"] == 1
    assert visible["visibility"][0]["first_visible_time_s"] == pytest.approx(0.010)
    coarse = downsample_event_visibility(rows, events, stride_steps=20)
    assert coarse["events_with_at_least_one_observed_sample"] == 0

    # A terminal row outside the fixed sample grid must not be appended silently.
    tail_rows = [_step(i, speed_m_s=0.0) for i in range(31)]
    for index in range(21, 31):
        tail_rows[index]["either_side_tangent_speed_weighted_max_m_s"] = 0.2
    tail_events, _ = scan_slip_proxy_runs(tail_rows, config)
    fixed_grid = downsample_event_visibility(tail_rows, tail_events, stride_steps=20)
    assert fixed_grid["sampled_row_count"] == 2
    assert fixed_grid["events_with_at_least_one_observed_sample"] == 0

    for invalid_rows in ([], [_step(0)]):
        with pytest.raises(ValueError, match="at least two"):
            downsample_event_visibility(invalid_rows, [], stride_steps=1)
    for invalid_stride in (0, True, 1.5):
        with pytest.raises(ValueError, match="positive integer"):
            downsample_event_visibility(rows, events, stride_steps=invalid_stride)


def test_real_episode_full_step_contact_coordinates_and_labels() -> None:
    config = SlipProxyConfig()
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    object_geom = int(model.geom("object_geom").id)
    pad_geoms = {
        "left": int(model.geom("left_pad").id),
        "right": int(model.geom("right_pad").id),
    }
    rows, points, summary = run_contact_episode(
        "center", (0.0, 0.0), 1.5, config, include_point_rows=True
    )
    assert summary["outcome"] == "SUCCESS"
    assert summary["full_step_row_count"] == len(rows)
    assert summary["point_row_count"] == len(points)
    assert summary["effective_pad_object_slide_mu_observed"] == [1.5]
    assert len(rows) > 400
    assert rows[0]["time_s"] == 0.0
    assert all(b["time_s"] > a["time_s"] for a, b in pairwise(rows))
    assert all(b["time_s"] - a["time_s"] == pytest.approx(0.002, abs=1e-10)
               for a, b in pairwise(rows))
    assert {point["side"] for point in points} == {"left", "right"}
    assert {point["episode_id"] for point in points} == {"center"}
    assert all(point["force_normal_local_n"] >= 0 for point in points)
    assert all(point["effective_slide_mu"] == pytest.approx(1.5) for point in points)
    for point in points:
        assert np.linalg.norm([point[f"normal_{axis}_world"] for axis in "xyz"]) == pytest.approx(1.0)
        assert {point["geom_0"], point["geom_1"]} == {pad_geoms[point["side"]], object_geom}
        normal = np.array([point[f"normal_{axis}_world"] for axis in "xyz"])
        tangent_1 = np.array([point[f"tangent_1_{axis}_world"] for axis in "xyz"])
        tangent_2 = np.array([point[f"tangent_2_{axis}_world"] for axis in "xyz"])
        frame = np.stack((normal, tangent_1, tangent_2))
        assert frame @ frame.T == pytest.approx(np.eye(3), abs=1e-8)
        assert all(np.isfinite(point[f"effective_friction_{index}"]) for index in range(1, 5))
        force_tangent = np.array(
            [point["force_tangent_1_local_n"], point["force_tangent_2_local_n"]]
        )
        assert point["force_tangent_norm_n"] == pytest.approx(np.linalg.norm(force_tangent))
        assert all(
            np.isfinite(point[name])
            for name in (
                "torque_normal_local_nm",
                "torque_tangent_1_local_nm",
                "torque_tangent_2_local_nm",
            )
        )
        tangent = np.array([point[f"relative_tangent_v{axis}_world_m_s"] for axis in "xyz"])
        assert float(normal @ tangent) == pytest.approx(0.0, abs=1e-9)
        assert point["relative_tangent_speed_m_s"] == pytest.approx(float(np.linalg.norm(tangent)))
    for row in rows:
        assert row["step_index"] >= 0
        assert row["label_eligible"] == int(
            row["command_phase"] in (Phase.LIFT_OBJECT, Phase.HOLD_OBJECT)
            and row["bilateral_force_valid"]
        )
        if row["slip_proxy_binary"] == 1:
            assert row["label_eligible"] == 1
            assert row["label_state"] == "SLIP_PROXY"
        if not row["label_eligible"]:
            assert row["slip_proxy_binary"] is None
            assert row["label_state"] == "NOT_EVALUABLE"
        if row["online_label_state"] == "PENDING_CANDIDATE":
            assert row["online_confirmed_binary"] is None
            assert row["high_speed_candidate"] == 1

    for field, summary_field in (
        ("bilateral_force_validity_loss_event", "bilateral_force_validity_loss_times_s"),
        ("bilateral_geometric_contact_loss_event", "bilateral_geometric_contact_loss_times_s"),
    ):
        event_times = [row["time_s"] for row in rows if row[field]]
        assert event_times == summary[summary_field]
        assert len(event_times) == summary[summary_field.replace("times_s", "count")]
        assert summary[f"first_{summary_field[:-7]}time_s"] == (
            event_times[0] if event_times else None
        )
    for previous, current in pairwise(rows):
        previous_eligible_phase = previous["command_phase"] in (
            Phase.LIFT_OBJECT, Phase.HOLD_OBJECT
        )
        current_eligible_phase = current["command_phase"] in (
            Phase.LIFT_OBJECT, Phase.HOLD_OBJECT
        )
        assert current["bilateral_force_validity_loss_event"] == int(
            previous_eligible_phase
            and current_eligible_phase
            and previous["bilateral_force_valid"]
            and not current["bilateral_force_valid"]
        )
        assert current["bilateral_geometric_contact_loss_event"] == int(
            previous_eligible_phase
            and current_eligible_phase
            and previous["geometric_bilateral_contact"]
            and not current["geometric_bilateral_contact"]
        )


def test_known_free_body_twist_matches_same_point_jacobian_and_contact_projection() -> None:
    """An identity-oriented free body's rigid twist has a known world-point velocity."""
    env = PinchLiftEnv()
    model, data = env.model, env.data
    data.qpos[env.joints["approach_x"]] = 0.0
    data.qpos[env.joints["left_close"]] = 0.030
    data.qpos[env.joints["right_close"]] = 0.030
    free_qpos = env.joints["object_free"]
    data.qpos[free_qpos : free_qpos + 7] = (0.0, 0.0, 0.060, 1.0, 0.0, 0.0, 0.0)
    linear_velocity = np.array([0.03, -0.04, 0.06])
    angular_velocity = np.array([0.25, -0.30, 0.50])
    data.qvel[:] = 0.0
    free_dof = env.dofs["object_free"]
    data.qvel[free_dof : free_dof + 6] = (*linear_velocity, *angular_velocity)
    mujoco.mj_forward(model, data)

    points = extract_pad_object_contacts(model, data, env.geoms)
    assert {point["side"] for point in points} == {"left", "right"}
    object_center = np.asarray(data.xpos[env.object_body]).copy()
    for point in points:
        world_point = np.array([point[f"contact_{axis}_world_m"] for axis in "xyz"])
        expected_velocity = linear_velocity + np.cross(
            angular_velocity, world_point - object_center
        )
        object_jacobian = np.zeros((3, model.nv))
        mujoco.mj_jac(model, data, object_jacobian, None, world_point, env.object_body)
        assert object_jacobian @ data.qvel == pytest.approx(expected_velocity, abs=1e-10)

        pad_body = int(model.geom_bodyid[env.geoms[f'{point["side"]}_pad']])
        pad_jacobian = np.zeros((3, model.nv))
        mujoco.mj_jac(model, data, pad_jacobian, None, world_point, pad_body)
        assert pad_jacobian @ data.qvel == pytest.approx(np.zeros(3), abs=1e-10)
        extracted_velocity = np.array(
            [point[f"object_minus_pad_v{axis}_world_m_s"] for axis in "xyz"]
        )
        assert extracted_velocity == pytest.approx(expected_velocity, abs=1e-10)

        normal = np.array([point[f"normal_{axis}_world"] for axis in "xyz"])
        expected_normal_speed = float(expected_velocity @ normal)
        expected_tangent = expected_velocity - expected_normal_speed * normal
        extracted_tangent = np.array(
            [point[f"relative_tangent_v{axis}_world_m_s"] for axis in "xyz"]
        )
        assert point["relative_normal_speed_m_s"] == pytest.approx(
            expected_normal_speed, abs=1e-10
        )
        assert extracted_tangent == pytest.approx(expected_tangent, abs=1e-10)
        assert point["relative_tangent_speed_m_s"] == pytest.approx(
            np.linalg.norm(expected_tangent), abs=1e-10
        )

    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)
    stationary_points = extract_pad_object_contacts(model, data, env.geoms)
    assert {point["side"] for point in stationary_points} == {"left", "right"}
    assert all(
        point["relative_tangent_speed_m_s"] == pytest.approx(0.0, abs=1e-12)
        for point in stationary_points
    )


def test_contact_priority_and_same_condition_replay() -> None:
    config = SlipProxyConfig()
    first, _, summary_first = run_contact_episode("repeat", (0.0, 0.0), 1.5, config)
    second, _, summary_second = run_contact_episode("repeat", (0.0, 0.0), 1.5, config)
    assert first == second
    assert summary_first == summary_second

    _, _, object_change = run_contact_episode(
        "object_change", (0.0, 0.0), 1.5, config, object_slide_mu_override=0.2
    )
    _, _, pad_change = run_contact_episode("pad_change", (0.0, 0.0), 0.5, config)
    assert object_change["effective_pad_object_slide_mu_observed"] == [1.5]
    assert pad_change["effective_pad_object_slide_mu_observed"] == [0.5]
