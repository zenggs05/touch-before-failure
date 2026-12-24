import csv

import pytest

from touch_before_failure.w1_simulation import (
    run_joint_feedback,
    run_joint_motor,
    run_sliding_block,
    write_csv,
)


def test_joint_actuator_moves_carriage():
    rows = run_joint_motor()
    assert rows[0]["time_s"] > 0
    assert rows[-1]["joint_position_m"] > 0.01
    assert max(row["motor_force_n"] for row in rows) > 0


def test_ground_contact_and_motion():
    rows, _, _ = run_sliding_block()
    assert any(row["contact_count"] > 0 for row in rows)
    assert max(row["normal_force_n"] for row in rows) > 0
    assert rows[-1]["x_m"] > rows[0]["x_m"]


def test_friction_changes_displacement():
    low, _, _ = run_sliding_block(friction=0.2)
    high, _, _ = run_sliding_block(friction=1.2)
    assert low[-1]["x_m"] > high[-1]["x_m"] + 0.05


def test_invalid_parameters():
    with pytest.raises(ValueError):
        run_sliding_block(friction=0)
    with pytest.raises(ValueError):
        run_joint_motor(duration=0)
    with pytest.raises(ValueError):
        run_joint_feedback("position", target=float("nan"))
    with pytest.raises(ValueError):
        run_joint_feedback("torque", target=0.1)
    with pytest.raises(ValueError):
        run_sliding_block(sample_every=0)


def test_position_and_velocity_feedback_are_distinct_and_converge():
    position = run_joint_feedback("position", target=0.15)
    velocity = run_joint_feedback("velocity", target=0.2)
    assert abs(position[-1]["error"]) < 0.005
    assert abs(velocity[-1]["error"]) < 0.02
    assert position[-1]["joint_position_m"] > 0.14
    assert velocity[-1]["joint_velocity_m_s"] > 0.18
    assert all(abs(row["control_command_n"]) <= 1 for row in position + velocity)


def test_collision_contacts_match_post_step_state():
    snapshots = []

    def capture(model, data):
        block_id = model.body("block").id
        snapshots.append(
            (
                float(data.time),
                float(data.qpos[0]),
                float(data.xpos[block_id, 0]),
                float(data.qpos[2]),
                float(data.xpos[block_id, 2]),
            )
        )

    rows, _, _ = run_sliding_block(
        duration=0.25, push_force=0, sample_every=1, sample_callback=capture
    )
    assert len(rows) == len(snapshots) == 125
    for row, (time, qx, xpos, qz, zpos) in zip(rows, snapshots, strict=True):
        assert row["time_s"] == time
        assert row["x_m"] == pytest.approx(qx)
        assert row["x_m"] == pytest.approx(xpos)
        assert row["z_m"] == pytest.approx(qz)
        assert row["z_m"] == pytest.approx(zpos)
    first = next(index for index, row in enumerate(rows) if row["contact_count"] > 0)
    assert 0.08 < rows[first]["time_s"] < 0.11
    assert rows[first - 1]["contact_count"] == 0
    assert rows[first - 1]["z_m"] > 0.04
    assert rows[first]["z_m"] < 0.04
    assert rows[first]["minimum_contact_distance_m"] < 0
    assert rows[first]["normal_force_n"] > 0
    assert rows[-1]["z_m"] == pytest.approx(0.04, abs=0.001)


def test_identical_run_replays_exactly():
    first, _, _ = run_sliding_block(friction=0.4)
    second, _, _ = run_sliding_block(friction=0.4)
    assert first == second


def test_sampling_interval_does_not_change_trajectory_endpoint():
    fine, _, _ = run_sliding_block(sample_every=1)
    coarse, _, _ = run_sliding_block(sample_every=100)
    assert fine[-1]["x_m"] == coarse[-1]["x_m"]
    assert fine[-1]["z_m"] == coarse[-1]["z_m"]


def test_write_csv(tmp_path):
    path = tmp_path / "states.csv"
    write_csv(path, [{"time_s": 0.1, "x_m": 0.2}])
    with path.open(newline="", encoding="utf-8") as handle:
        assert list(csv.DictReader(handle)) == [{"time_s": "0.1", "x_m": "0.2"}]
