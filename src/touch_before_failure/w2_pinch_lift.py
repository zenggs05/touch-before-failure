"""Week 2: minimal two-finger pinch-and-lift MuJoCo task.

The gripper moves only through position actuators. The free object is never
teleported after reset or given an external force by the task controller.
Contact values, if logged, are simulation outputs and not tactile readings.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path

import mujoco

MODEL_PATH = Path(__file__).resolve().parents[2] / "assets" / "mjcf" / "pinch_lift_v0.xml"
TABLE_TOP_M = 0.04
OBJECT_HALF_HEIGHT_M = 0.02


class Phase(StrEnum):
    APPROACH = "APPROACH"
    CLOSE_GRIPPER = "CLOSE_GRIPPER"
    LIFT_OBJECT = "LIFT_OBJECT"
    HOLD_OBJECT = "HOLD_OBJECT"


class Outcome(StrEnum):
    RUNNING = "RUNNING"
    SUCCESS = "SUCCESS"
    OBJECT_DROPPED = "OBJECT_DROPPED"
    GRASP_TIMEOUT = "GRASP_TIMEOUT"
    COLLISION_FAILURE = "COLLISION_FAILURE"


@dataclass(frozen=True)
class TaskConfig:
    approach_timeout_s: float = 1.2
    close_timeout_s: float = 1.0
    lift_timeout_s: float = 1.1
    hold_duration_s: float = 0.4
    grasp_target_m: float = 0.030
    lift_target_m: float = 0.135
    lift_threshold_m: float = 0.035  # object bottom above table top


class PinchLiftEnv:
    """Deterministic task state machine around a physical MuJoCo model."""

    def __init__(self, config: TaskConfig | None = None, model: mujoco.MjModel | None = None) -> None:
        self.config = config or TaskConfig()
        self.model = model if model is not None else mujoco.MjModel.from_xml_path(str(MODEL_PATH))
        self.data = mujoco.MjData(self.model)
        self.joints = {
            name: int(self.model.joint(name).qposadr[0])
            for name in ("approach_x", "lift_z", "left_close", "right_close", "object_free")
        }
        self.dofs = {
            name: int(self.model.joint(name).dofadr[0])
            for name in ("approach_x", "lift_z", "left_close", "right_close", "object_free")
        }
        self.object_body = self.model.body("object").id
        self.gantry_body = self.model.body("gantry_z").id
        self.geoms = {
            name: self.model.geom(name).id
            for name in ("table", "palm", "left_pad", "right_pad", "object_geom")
        }
        self.phase = Phase.APPROACH
        self.outcome = Outcome.RUNNING
        self.phase_start_s = 0.0
        self.ever_bilateral = False
        self.ever_lifted = False
        self.stage_events: list[dict] = []
        self.reset()

    def reset(self, object_xy: tuple[float, float] = (0.0, 0.0)) -> dict:
        """Restore an episode; only the initial object pose is set explicitly."""
        x, y = object_xy
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("object_xy must contain finite coordinates")
        if abs(x) > 0.03 or abs(y) > 0.025:
            raise ValueError("object_xy is outside the task's initialization range")
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.joints["approach_x"]] = -0.10
        self.data.qpos[self.joints["lift_z"]] = 0.0
        self.data.qpos[self.joints["left_close"]] = 0.0
        self.data.qpos[self.joints["right_close"]] = 0.0
        free = self.joints["object_free"]
        self.data.qpos[free : free + 7] = (x, y, TABLE_TOP_M + OBJECT_HALF_HEIGHT_M, 1, 0, 0, 0)
        self.data.ctrl[:] = (-0.10, 0.0, 0.0, 0.0)
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self.phase = Phase.APPROACH
        self.outcome = Outcome.RUNNING
        self.phase_start_s = 0.0
        self.ever_bilateral = False
        self.ever_lifted = False
        self.stage_events = [{"time_s": 0.0, "event": "ENTER", "phase": self.phase.value}]
        return self.observe()

    def _contact_flags(self) -> tuple[int, int, bool, bool]:
        left = right = 0
        table = unintended = False
        g = self.geoms
        for i in range(self.data.ncon):
            pair = {int(self.data.contact[i].geom1), int(self.data.contact[i].geom2)}
            left += pair == {g["left_pad"], g["object_geom"]}
            right += pair == {g["right_pad"], g["object_geom"]}
            table |= pair == {g["table"], g["object_geom"]}
            unintended |= pair in (
                {g["table"], g["left_pad"]},
                {g["table"], g["right_pad"]},
                {g["table"], g["palm"]},
                {g["palm"], g["object_geom"]},
            )
        return left, right, table, unintended

    def observe(self) -> dict:
        """Snapshot state and contacts from the current, forward-evaluated time."""
        left, right, table, unintended = self._contact_flags()
        q = self.data.qpos
        object_pos = self.data.xpos[self.object_body]
        # Rotated box's lowest world-z point, not center minus a fixed half-height.
        half_sizes = self.model.geom_size[self.geoms["object_geom"]]
        rotation = self.data.xmat[self.object_body].reshape(3, 3)
        world_half_height = sum(abs(float(rotation[2, axis])) * float(half_sizes[axis]) for axis in range(3))
        object_bottom = float(object_pos[2] - world_half_height)
        left_pad_y = float(self.data.geom_xpos[self.geoms["left_pad"], 1])
        right_pad_y = float(self.data.geom_xpos[self.geoms["right_pad"], 1])
        gap = (
            right_pad_y
            - left_pad_y
            - float(self.model.geom_size[self.geoms["left_pad"], 1])
            - float(self.model.geom_size[self.geoms["right_pad"], 1])
        )
        return {
            "time_s": float(self.data.time),
            "phase": self.phase.value,
            "outcome": self.outcome.value,
            "approach_x_m": float(q[self.joints["approach_x"]]),
            "approach_v_m_s": float(self.data.qvel[self.dofs["approach_x"]]),
            "lift_z_m": float(q[self.joints["lift_z"]]),
            "lift_v_m_s": float(self.data.qvel[self.dofs["lift_z"]]),
            "left_close_m": float(q[self.joints["left_close"]]),
            "left_close_v_m_s": float(self.data.qvel[self.dofs["left_close"]]),
            "right_close_m": float(q[self.joints["right_close"]]),
            "right_close_v_m_s": float(self.data.qvel[self.dofs["right_close"]]),
            "gripper_gap_m": gap,
            "object_x_m": float(object_pos[0]),
            "object_y_m": float(object_pos[1]),
            "object_z_m": float(object_pos[2]),
            "object_vx_m_s": float(self.data.qvel[self.dofs["object_free"]]),
            "object_vy_m_s": float(self.data.qvel[self.dofs["object_free"] + 1]),
            "object_vz_m_s": float(self.data.qvel[self.dofs["object_free"] + 2]),
            "object_bottom_m": object_bottom,
            "object_clearance_m": object_bottom - TABLE_TOP_M,
            "left_contact": int(left > 0),
            "right_contact": int(right > 0),
            "left_contact_count": int(left),
            "right_contact_count": int(right),
            "table_contact": int(table),
            "unintended_collision": int(unintended),
            "approach_target_m": float(self.data.ctrl[0]),
            "left_target_m": float(self.data.ctrl[2]),
            "right_target_m": float(self.data.ctrl[3]),
            "lift_target_m": float(self.data.ctrl[1]),
            "approach_actuator_force_n": float(self.data.actuator_force[0]),
            "lift_actuator_force_n": float(self.data.actuator_force[1]),
            "left_actuator_force_n": float(self.data.actuator_force[2]),
            "right_actuator_force_n": float(self.data.actuator_force[3]),
        }

    def _enter(self, phase: Phase, reason: str) -> None:
        self.stage_events.append(
            {
                "time_s": float(self.data.time),
                "event": "EXIT",
                "phase": self.phase.value,
                "duration_s": float(self.data.time - self.phase_start_s),
                "reason": reason,
            }
        )
        self.phase = phase
        self.phase_start_s = float(self.data.time)
        self.stage_events.append({"time_s": float(self.data.time), "event": "ENTER", "phase": phase.value})

    def _finish(self, outcome: Outcome, reason: str) -> None:
        self.outcome = outcome
        self.stage_events.append(
            {
                "time_s": float(self.data.time),
                "event": "EXIT",
                "phase": self.phase.value,
                "duration_s": float(self.data.time - self.phase_start_s),
                "reason": reason,
            }
        )
        self.stage_events.append(
            {
                "time_s": float(self.data.time),
                "event": "TERMINAL",
                "phase": self.phase.value,
                "outcome": outcome.value,
                "reason": reason,
            }
        )

    def step(self) -> dict:
        if self.outcome != Outcome.RUNNING:
            raise RuntimeError("episode is terminal; call reset()")
        applied_phase = self.phase
        targets = {
            Phase.APPROACH: (0.0, 0.0, 0.0, 0.0),
            Phase.CLOSE_GRIPPER: (0.0, 0.0, self.config.grasp_target_m, self.config.grasp_target_m),
            Phase.LIFT_OBJECT: (
                0.0,
                self.config.lift_target_m,
                self.config.grasp_target_m,
                self.config.grasp_target_m,
            ),
            Phase.HOLD_OBJECT: (
                0.0,
                self.config.lift_target_m,
                self.config.grasp_target_m,
                self.config.grasp_target_m,
            ),
        }
        self.data.ctrl[:] = targets[self.phase]
        mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        state = self.observe()
        elapsed = state["time_s"] - self.phase_start_s
        bilateral = bool(state["left_contact"] and state["right_contact"])
        self.ever_bilateral |= bilateral
        self.ever_lifted |= state["object_clearance_m"] >= self.config.lift_threshold_m

        if state["unintended_collision"]:
            self._finish(Outcome.COLLISION_FAILURE, "gripper hit table or palm hit object")
        elif self.phase == Phase.APPROACH:
            if abs(state["approach_x_m"]) < 0.004:
                self._enter(Phase.CLOSE_GRIPPER, "approach target reached")
            elif elapsed >= self.config.approach_timeout_s:
                self._finish(Outcome.GRASP_TIMEOUT, "approach target not reached")
        elif self.phase == Phase.CLOSE_GRIPPER:
            if bilateral:
                self._enter(Phase.LIFT_OBJECT, "bilateral pad-object contact established")
            elif elapsed >= self.config.close_timeout_s:
                self._finish(Outcome.GRASP_TIMEOUT, "bilateral contact not established")
        elif self.phase == Phase.LIFT_OBJECT:
            if state["object_clearance_m"] >= self.config.lift_threshold_m and bilateral:
                self._enter(Phase.HOLD_OBJECT, "lift clearance and bilateral contact reached")
            elif elapsed >= self.config.lift_timeout_s:
                self._finish(Outcome.OBJECT_DROPPED, "object did not rise with gripper")
        elif self.phase == Phase.HOLD_OBJECT:
            if not bilateral or state["object_clearance_m"] < self.config.lift_threshold_m:
                self._finish(Outcome.OBJECT_DROPPED, "grip or lift height lost during hold")
            elif elapsed >= self.config.hold_duration_s:
                centered = (
                    abs(state["object_x_m"] - state["approach_x_m"]) < 0.025
                    and abs(state["object_y_m"]) < 0.03
                )
                if self.ever_bilateral and self.ever_lifted and centered and not state["table_contact"]:
                    self._finish(Outcome.SUCCESS, "lift maintained with bilateral contact")
                else:
                    self._finish(Outcome.OBJECT_DROPPED, "final lifted grasp criteria unmet")

        state["phase"] = self.phase.value
        state["command_phase"] = applied_phase.value
        state["outcome"] = self.outcome.value
        return state

    def run_episode(
        self,
        object_xy: tuple[float, float] = (0.0, 0.0),
        max_steps: int = 2500,
        sample_every: int = 10,
        frame_callback=None,
    ) -> tuple[list[dict], dict]:
        if max_steps < 1 or sample_every < 1:
            raise ValueError("max_steps and sample_every must be positive")
        self.reset(object_xy)
        initial = self.observe()
        initial["command_phase"] = "INITIAL"
        rows = [initial]
        for step in range(max_steps):
            state = self.step()
            if frame_callback is not None and step % sample_every == 0:
                frame_callback(self.model, self.data, state)
            if (
                step % sample_every == 0
                or state["phase"] != state["command_phase"]
                or self.outcome != Outcome.RUNNING
            ):
                rows.append(state)
            if self.outcome != Outcome.RUNNING:
                break
        if self.outcome == Outcome.RUNNING:
            self._finish(Outcome.GRASP_TIMEOUT, "global maximum step count reached")
            last_state = self.observe()
            last_state["command_phase"] = self.phase.value
            if rows[-1]["time_s"] == last_state["time_s"]:
                rows[-1] = last_state
            else:
                rows.append(last_state)
        summary = {
            "outcome": self.outcome.value,
            "object_xy_initial_m": list(object_xy),
            "elapsed_simulation_s": float(self.data.time),
            "stage_events": self.stage_events.copy(),
            "ever_bilateral_contact": bool(self.ever_bilateral),
            "ever_lifted": bool(self.ever_lifted),
            "final_object_clearance_m": rows[-1]["object_clearance_m"],
            "final_left_contact": rows[-1]["left_contact"],
            "final_right_contact": rows[-1]["right_contact"],
            "final_table_contact": rows[-1]["table_contact"],
        }
        return rows, summary


def run_unloaded_closure(duration_s: float = 0.3, sample_every: int = 10) -> list[dict]:
    """Isolated finger servo diagnostic with the object parked away *before* stepping.

    This is not an episode of the task state machine. The object is initially
    placed at x=0.2 m on the table, outside the gripper workspace; it is never
    moved by the diagnostic controller during integration.
    """
    if not math.isfinite(duration_s) or duration_s <= 0 or sample_every < 1:
        raise ValueError("duration_s and sample_every must be positive")
    env = PinchLiftEnv()
    model, data = env.model, env.data
    mujoco.mj_resetData(model, data)
    data.qpos[env.joints["approach_x"]] = 0.0
    free = env.joints["object_free"]
    data.qpos[free : free + 7] = (0.2, 0.0, TABLE_TOP_M + OBJECT_HALF_HEIGHT_M, 1, 0, 0, 0)
    data.ctrl[:] = (0.0, 0.0, 0.03, 0.03)
    mujoco.mj_forward(model, data)

    def snapshot() -> dict:
        state = env.observe()
        return {
            "time_s": state["time_s"],
            "left_close_m": state["left_close_m"],
            "right_close_m": state["right_close_m"],
            "left_close_v_m_s": state["left_close_v_m_s"],
            "right_close_v_m_s": state["right_close_v_m_s"],
            "left_pad_y_m": float(data.geom_xpos[env.geoms["left_pad"], 1]),
            "right_pad_y_m": float(data.geom_xpos[env.geoms["right_pad"], 1]),
            "gripper_gap_m": state["gripper_gap_m"],
            "left_object_contact": state["left_contact"],
            "right_object_contact": state["right_contact"],
            "unintended_collision": state["unintended_collision"],
        }

    rows = [snapshot()]
    steps = math.ceil(duration_s / model.opt.timestep)
    for step in range(steps):
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        if (step + 1) % sample_every == 0 or step == steps - 1:
            rows.append(snapshot())
    return rows
