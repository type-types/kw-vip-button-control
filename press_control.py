"""Control PiPER actuators and measure contact with numbered MuJoCo buttons."""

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
    forbidden_contact: bool
    min_panel_clearance_mm: float
    max_other_mm: float
    forbidden_pairs: tuple[str, ...]


def _arm_geometry(model):
    bodies = {model.body("base_link").id}
    bodies.update(model.body(f"link{i}").id for i in range(1, 9))
    return np.array([i for i in range(model.ngeom) if model.geom_bodyid[i] in bodies])


def _panel_clearance(model, arm, panel, axis):
    """Signed clearance of each entire primitive to the infinite panel front plane."""
    geom_types = model.geom_type[arm]
    sizes = model.geom_size[arm]
    caps = geom_types == mujoco.mjtGeom.mjGEOM_CAPSULE
    cylinders = geom_types == mujoco.mjtGeom.mjGEOM_CYLINDER
    boxes = geom_types == mujoco.mjtGeom.mjGEOM_BOX
    if not np.all(caps | cylinders | boxes):
        raise ValueError("Unsupported arm collision shape")

    def measure(state):
        projected_axes = np.abs((axis @ state.geom_xmat[arm].reshape(-1, 3, 3)))
        z = np.minimum(projected_axes[:, 2], 1.0)
        extent = sizes[:, 0].copy()
        extent[caps] += sizes[caps, 1] * z[caps]
        extent[cylinders] = (sizes[cylinders, 0] * np.sqrt(1.0 - np.square(z[cylinders]))
                             + sizes[cylinders, 1] * z[cylinders])
        extent[boxes] = np.sum(sizes[boxes] * projected_axes[boxes], axis=1)
        panel_axes = state.geom_xmat[panel].reshape(3, 3)
        face = state.geom_xpos[panel] @ axis - np.abs(axis @ panel_axes) @ model.geom_size[panel]
        return face - (state.geom_xpos[arm] @ axis + extent)

    return measure


def press_button(model, data, *, floor=3, timeout_s=8.0):
    """Advance live physics at 2 ms and yield observation frames at about 30 Hz."""
    mujoco.mj_forward(model, data)
    names = [f"joint{i}" for i in range(1, 7)]
    joint_ids = [model.joint(n).id for n in names]
    qaddr = model.jnt_qposadr[joint_ids]
    actuators = [model.actuator(n).id for n in names]
    limits = model.jnt_range[joint_ids]
    fingers = [model.geom(n).id for n in ("finger_pad_left", "finger_pad_right")]
    arm = _arm_geometry(model)
    arm_ids = set(arm)
    panel = model.geom("panel").id
    buttons = {model.geom(f"button_{n}_geom").id: model.joint(f"button_{n}_slide").id
               for n in (3, 4, 5)}
    target = model.geom(f"button_{floor}_geom").id
    target_slide = buttons[target]
    target_q = model.jnt_qposadr[target_slide]
    others = [model.jnt_qposadr[joint] for geom, joint in buttons.items() if geom != target]
    obstacles = {panel, *buttons}
    wrist = model.site("ee_site").id
    gripper = model.actuator("gripper").id
    scratch = mujoco.MjData(model)
    scratch.qpos[:] = data.qpos
    for name in ("joint7", "joint8"):
        scratch.qpos[model.jnt_qposadr[model.joint(name).id]] = 0
    initial = data.qpos[qaddr].copy()
    axis = data.xaxis[target_slide].copy()
    center = data.geom_xpos[target].copy() - data.qpos[target_q] * axis
    clearance = _panel_clearance(model, arm, panel, axis)

    def solve(point, seed):
        def residual(q):
            scratch.qpos[qaddr] = q
            mujoco.mj_kinematics(model, scratch)
            tip = scratch.geom_xpos[fingers].mean(axis=0)
            direction = tip - scratch.site_xpos[wrist]
            direction /= np.linalg.norm(direction)
            return np.r_[tip - point, 0.12 * (direction - axis),
                         np.minimum(0.0, clearance(scratch) - 0.004),
                         0.001 * (q - seed)]

        result = least_squares(residual, np.clip(seed, *limits.T), bounds=limits.T,
                               max_nfev=120, ftol=1e-7, xtol=1e-7)
        return result.x

    approach = solve(center - 0.105 * axis, initial)
    press = solve(center + 0.007 * axis, approach)
    stages = (("approach", approach, 2.0), ("press", press, 2.5),
              ("retreat", approach, 1.0))
    start_time = data.time
    max_contact_mm = 0.0
    max_other_mm = 0.0
    min_clearance = float(min(clearance(data)) * 1000)
    forbidden = set()
    frame_contact = False
    last = initial
    timestep = model.opt.timestep
    frame_stride = max(1, round(1 / (30 * timestep)))

    def hold_position():
        data.ctrl[actuators] = data.qpos[qaddr]
        data.ctrl[gripper] = data.joint("joint7").qpos[0]

    def sample(stage):
        return PressSample(stage, float(data.time - start_time), float(data.qpos[target_q] * 1000),
                           max_contact_mm, frame_contact, bool(forbidden), min_clearance,
                           max_other_mm, tuple(sorted(forbidden)))

    for stage, goal, duration in stages:
        segment_start = data.time
        for step in range(round(duration / timestep)):
            progress = min(1.0, (data.time - segment_start) / (duration * 0.75))
            smooth = progress * progress * (3.0 - 2.0 * progress)
            data.ctrl[actuators] = last + smooth * (goal - last)
            data.ctrl[gripper] = 0
            mujoco.mj_step(model, data)
            # Refresh contacts and world poses for the same instant as the measured displacement.
            mujoco.mj_forward(model, data)
            touching = False
            for c in data.contact:
                a, b = int(c.geom1), int(c.geom2)
                if b in arm_ids:
                    a, b = b, a
                if a not in arm_ids or b not in obstacles:
                    continue
                if a in fingers and b == target:
                    touching = True
                else:
                    forbidden.add(f"{model.geom(a).name}/{model.geom(b).name}")
            observed = float(data.qpos[target_q] * 1000)
            min_clearance = min(min_clearance, float(min(clearance(data))) * 1000)
            max_other_mm = max(max_other_mm, float(np.max(np.abs(data.qpos[others]))) * 1000)
            if touching:
                max_contact_mm = max(max_contact_mm, observed)
            frame_contact |= touching
            if forbidden or min_clearance < 0.0:
                hold_position()
                yield sample("collision")
                return
            if data.time - start_time >= timeout_s:
                hold_position()
                yield sample("timeout")
                return
            reached = stage == "press" and touching and observed >= 10.0
            if reached or step % frame_stride == 0:
                yield sample(stage)
                frame_contact = False
            if reached:
                break
        last = data.ctrl[actuators].copy()
    yield sample("done")
