import csv

import pytest

from touch_before_failure.w1_simulation import (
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


def test_write_csv(tmp_path):
    path = tmp_path / "states.csv"
    write_csv(path, [{"time_s": 0.1, "x_m": 0.2}])
    with path.open(newline="", encoding="utf-8") as handle:
        assert list(csv.DictReader(handle)) == [{"time_s": "0.1", "x_m": "0.2"}]
