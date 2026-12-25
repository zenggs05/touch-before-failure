"""Physical and state-machine regression checks for PinchLift-v0."""

import xml.etree.ElementTree as ET

import mujoco
import pytest

from touch_before_failure.w2_pinch_lift import (
    MODEL_PATH,
    OBJECT_HALF_HEIGHT_M,
    TABLE_TOP_M,
    Outcome,
    Phase,
    PinchLiftEnv,
    TaskConfig,
    run_unloaded_closure,
)


def _lowered_palm_model() -> mujoco.MjModel:
    """Inject a physical mounting fault, then let MuJoCo detect palm/object contact."""
    root = ET.parse(MODEL_PATH).getroot()
    palm = next(geom for geom in root.findall(".//geom") if geom.get("name") == "palm")
    palm.set("pos", "0 0 -0.075")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def test_model_dimensions_and_free_object() -> None:
    env = PinchLiftEnv()
    m = env.model
    assert m.opt.timestep == pytest.approx(0.002)
    assert m.opt.gravity[2] == pytest.approx(-9.81)
    assert m.geom_pos[env.geoms["table"], 2] + m.geom_size[env.geoms["table"], 2] == pytest.approx(
        TABLE_TOP_M
    )
    assert m.geom_size[env.geoms["object_geom"], 2] == pytest.approx(OBJECT_HALF_HEIGHT_M)
    assert m.body_mass[env.object_body] == pytest.approx(0.08)
    assert m.joint("object_free").type == mujoco.mjtJoint.mjJNT_FREE
    assert m.nu == 4


def test_initial_object_falls_and_settles_on_table() -> None:
    env = PinchLiftEnv()
    initial = env.observe()
    assert initial["object_clearance_m"] == pytest.approx(0, abs=1e-10)
    assert initial["gripper_gap_m"] == pytest.approx(0.094)
    for _ in range(60):
        state = env.step()
    assert state["table_contact"] == 1
    assert abs(state["object_clearance_m"]) < 0.001
    assert state["object_z_m"] < initial["object_z_m"]


def test_isolated_unloaded_finger_closure_is_symmetric() -> None:
    rows = run_unloaded_closure()
    assert rows[0]["gripper_gap_m"] == pytest.approx(0.094)
    assert rows[-1]["gripper_gap_m"] == pytest.approx(0.034, abs=1e-4)
    assert rows[-1]["left_close_m"] == pytest.approx(0.03, abs=1e-4)
    assert rows[-1]["right_close_m"] == pytest.approx(0.03, abs=1e-4)
    assert rows[-1]["left_pad_y_m"] > rows[0]["left_pad_y_m"]
    assert rows[-1]["right_pad_y_m"] < rows[0]["right_pad_y_m"]
    assert any(row["left_close_v_m_s"] > 0 for row in rows)
    assert any(row["right_close_v_m_s"] > 0 for row in rows)
    assert all(
        not row["left_object_contact"]
        and not row["right_object_contact"]
        and not row["unintended_collision"]
        for row in rows
    )


def test_success_requires_sustained_physical_lift_and_ordered_stage_events() -> None:
    env = PinchLiftEnv()
    rows, summary = env.run_episode(sample_every=10)
    assert summary["outcome"] == Outcome.SUCCESS
    assert summary["ever_bilateral_contact"]
    assert summary["ever_lifted"]
    assert rows[-1]["left_contact"] == rows[-1]["right_contact"] == 1
    assert rows[-1]["table_contact"] == 0
    assert rows[-1]["object_clearance_m"] > env.config.lift_threshold_m
    assert rows[-1]["object_z_m"] > rows[0]["object_z_m"]
    assert [e["phase"] for e in summary["stage_events"] if e["event"] == "ENTER"] == [
        phase.value for phase in Phase
    ]
    exits = [e for e in summary["stage_events"] if e["event"] == "EXIT"]
    assert len(exits) == 4
    assert all(e["duration_s"] > 0 for e in exits)
    assert sum(e["duration_s"] for e in exits) == pytest.approx(summary["elapsed_simulation_s"])
    assert summary["stage_events"][-1]["outcome"] == Outcome.SUCCESS
    assert rows[-1]["time_s"] == pytest.approx(summary["elapsed_simulation_s"])


@pytest.mark.parametrize(
    ("config", "expected"),
    [
        (TaskConfig(grasp_target_m=0.0), Outcome.GRASP_TIMEOUT),
        (TaskConfig(lift_target_m=0.0), Outcome.OBJECT_DROPPED),
    ],
)
def test_disabled_actuation_fails_for_physical_reasons(config: TaskConfig, expected: Outcome) -> None:
    env = PinchLiftEnv(config=config)
    rows, summary = env.run_episode(sample_every=100)
    assert summary["outcome"] == expected
    assert rows[-1]["outcome"] == expected
    assert rows[-1]["time_s"] == pytest.approx(summary["elapsed_simulation_s"])
    assert summary["stage_events"][-1]["event"] == "TERMINAL"


def test_lowered_palm_creates_collision_failure() -> None:
    env = PinchLiftEnv(model=_lowered_palm_model())
    rows, summary = env.run_episode(sample_every=100)
    assert summary["outcome"] == Outcome.COLLISION_FAILURE
    assert rows[-1]["unintended_collision"] == 1
    assert summary["elapsed_simulation_s"] < 0.5
    assert summary["stage_events"][-1]["reason"] == "gripper hit table or palm hit object"


def test_reset_clears_state_and_identical_run_replays_exactly() -> None:
    env = PinchLiftEnv()
    first_rows, first_summary = env.run_episode(object_xy=(0.01, 0.005))
    reset = env.reset(object_xy=(0.01, 0.005))
    assert reset["time_s"] == 0
    assert reset["phase"] == Phase.APPROACH
    assert reset["outcome"] == Outcome.RUNNING
    assert reset["object_x_m"] == pytest.approx(0.01)
    assert reset["object_y_m"] == pytest.approx(0.005)
    assert env.ever_bilateral is False
    assert env.ever_lifted is False
    assert env.data.qvel.sum() == pytest.approx(0)
    assert len(env.stage_events) == 1
    second_rows, second_summary = env.run_episode(object_xy=(0.01, 0.005))
    assert first_rows == second_rows
    assert first_summary == second_summary


def test_sampling_and_render_callback_use_same_post_step_state() -> None:
    env = PinchLiftEnv()
    captures = []

    def capture(model: mujoco.MjModel, data: mujoco.MjData, state: dict) -> None:
        captures.append(
            (
                state["time_s"],
                float(data.time),
                state["object_z_m"],
                float(data.xpos[model.body("object").id, 2]),
            )
        )

    rows, _ = env.run_episode(sample_every=10, frame_callback=capture)
    recorded_times = {row["time_s"] for row in rows}
    assert len(captures) > 20
    for logged_time, data_time, logged_z, data_z in captures:
        assert logged_time == data_time
        assert logged_z == data_z
        assert logged_time in recorded_times


def test_global_step_limit_keeps_terminal_row_in_sync() -> None:
    env = PinchLiftEnv()
    rows, summary = env.run_episode(max_steps=2, sample_every=100)
    assert summary["outcome"] == Outcome.GRASP_TIMEOUT
    assert rows[-1]["time_s"] == pytest.approx(0.004)
    assert rows[-1]["outcome"] == Outcome.GRASP_TIMEOUT
    assert rows[-1]["time_s"] == summary["elapsed_simulation_s"]
    assert summary["stage_events"][-1]["reason"] == "global maximum step count reached"


def test_invalid_initialization_is_rejected() -> None:
    env = PinchLiftEnv()
    with pytest.raises(ValueError):
        env.reset((0.031, 0.0))
    with pytest.raises(ValueError):
        env.reset((0.0, float("nan")))
    with pytest.raises(ValueError):
        env.run_episode(max_steps=0)
    with pytest.raises(ValueError):
        env.run_episode(sample_every=0)
