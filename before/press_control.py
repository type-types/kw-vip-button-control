"""Position-control a simulated PiPER finger pad against the sliding button."""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.optimize import least_squares


@dataclass(frozen=True)
class PressSample:
    stage: str
    time_s: float
    displacement_mm: float
    max_contact_mm: float
    contact: bool


def press_button(model, data, *, timeout_s=8.0):
    """Advance an initialized simulation in place, yielding roughly 30 samples/s.

    The caller sets the panel and arm starting conditions before calling. IK uses
    a private scratch state. Only actuator targets are changed on the live arm.
    """
    mujoco.mj_forward(model, data)
    names = [f"joint{i}" for i in range(1, 7)]
    joint_ids = [model.joint(n).id for n in names]
    qaddr = model.jnt_qposadr[joint_ids]
    actuators = [model.actuator(n).id for n in names]
    limits = model.jnt_range[joint_ids]
    finger_ids = [model.geom(n).id for n in ("finger_pad_left", "finger_pad_right")]
    button_geom = model.geom("button_3_geom").id
    slide = model.joint("button_3_slide").id
    slide_q = model.jnt_qposadr[slide]
    wrist = model.site("ee_site").id
    gripper = model.actuator("gripper").id
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos
    scratch.qpos[model.jnt_qposadr[model.joint("joint7").id]] = 0
    scratch.qpos[model.jnt_qposadr[model.joint("joint8").id]] = 0
    initial = data.qpos[qaddr].copy()
    axis = data.xaxis[slide].copy()
    button_center = data.geom_xpos[button_geom].copy()
    start_displacement = data.qpos[slide_q]
    start_time = data.time
    max_contact_mm = 0.0
    elapsed = 0.0
    displacement = 0.0
    touching = False
    timestep = model.opt.timestep

    def solve(point, seed):
        def residual(q):
            scratch.qpos[qaddr] = q
            mujoco.mj_kinematics(model, scratch)
            tip = scratch.geom_xpos[finger_ids].mean(axis=0)
            direction = tip - scratch.site_xpos[wrist]
            direction /= max(np.linalg.norm(direction), 1e-9)
            return np.r_[tip - point, 0.09 * (direction - axis), 0.002 * (q - seed)]

        result = least_squares(residual, np.clip(seed, *limits.T), bounds=limits.T,
                               max_nfev=120, ftol=1e-7, xtol=1e-7)
        return result.x

    approach_point = button_center - 0.085 * axis
    approach = solve(approach_point, initial)
    press = solve(button_center + 0.018 * axis, approach)
    stages = (("approach", approach, 2.0), ("press", press, 2.5),
              ("retreat", approach, 0.8))
    last = initial
    frame_stride = max(1, round(1 / (30 * timestep)))
    for stage, target, duration in stages:
        segment_start = data.time
        frame_contact = False
        for step in range(round(duration / timestep)):
            progress = min(1.0, (data.time - segment_start) / (duration * 0.75))
            smooth = progress * progress * (3.0 - 2.0 * progress)
            data.ctrl[actuators] = last + smooth * (target - last)
            data.ctrl[gripper] = 0
            mujoco.mj_step(model, data)
            elapsed = data.time - start_time
            displacement = float((data.qpos[slide_q] - start_displacement) * 1000)
            touching = any(
                (int(c.geom1) in finger_ids and c.geom2 == button_geom)
                or (int(c.geom2) in finger_ids and c.geom1 == button_geom)
                for c in data.contact
            )
            frame_contact |= touching
            if touching:
                max_contact_mm = max(max_contact_mm, displacement)
            if elapsed >= timeout_s:
                yield PressSample("timeout", elapsed, displacement, max_contact_mm, frame_contact)
                return
            reached = stage == "press" and touching and displacement >= 10.0
            if reached or step % frame_stride == 0:
                yield PressSample(stage, elapsed, displacement, max_contact_mm, frame_contact)
                frame_contact = False
            if reached:
                break
        last = data.ctrl[actuators].copy()
    yield PressSample("done", elapsed, displacement, max_contact_mm, touching)
