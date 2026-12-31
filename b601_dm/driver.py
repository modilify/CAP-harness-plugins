# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Stateless planning in the arm base frame. Only the policy can advance its CAP scene."""

import json
import math
import os
from functools import cache
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .calibration import Calibration
from .telemetry import JOINTS, Telemetry, finite, numbers

ROOT = Path(__file__).parent
LABELS = json.loads((ROOT / "locales.json").read_text(encoding="utf-8"))
CAP = json.loads((ROOT / "package.json").read_text(encoding="utf-8"))["cap"]
PROFILE = CAP["models"][0]["model"]
FINGERS = ("gripper_joint1", "gripper_joint2")
NOMINAL = np.deg2rad([[-150, 150], [-220, 0], [-220, 0], [-90, 90], [-90, 90], [-180, 180]])
MAX_SAMPLES = 4096


def _language():
    return os.getenv("CAP_LANGUAGE", "zh").lower().replace("_", "-").partition("-")[0]


def cap_set_language_reader(reader):
    global _language
    _language = reader


def tr(key, *args):
    return LABELS.get(_language(), LABELS["en"])["driver." + key].format(*args)


def _vector(value, name, size):
    try:
        return numbers(value, (size,))
    except (ValueError, TypeError, OverflowError):
        raise ValueError(tr("vector", name, size)) from None


def _between(value, name, low, high):
    if not finite(value) or not low <= value <= high:
        raise ValueError(tr("range", name, low, high))
    return float(value)


def _prefix(instance):
    if not isinstance(instance, str) or "/" in instance or not instance.isprintable() or instance != instance.strip():
        raise ValueError(tr("instance"))
    return instance + "/" if instance else ""


@cache
def _model():
    # Share only the immutable model. Each call owns its mutable data, including the IK solver.
    return mj.MjModel.from_xml_path(str(ROOT / (PROFILE + ".xml")))


def _pose(body):
    return {"xyz_m": body.xpos.tolist(), "quat_xyzw": body.xquat[[1, 2, 3, 0]].tolist()}


class B601DM(Telemetry):
    def __init__(self, config):
        settings = {key: config.get(key, field["default"]) for key, field in CAP["config"].items()}
        if config.get("profile", PROFILE) != PROFILE:
            raise ValueError(tr("profile"))
        self.speed = _between(settings["joint_speed_rad_s"], "joint_speed_rad_s", .001, 10)
        self.accel = _between(settings["joint_accel_rad_s2"], "joint_accel_rad_s2", .001, 100)
        self.opening_speed = _between(settings["opening_speed_s"], "opening_speed_s", .001, 10)
        self.model = _model()
        self.frames = tuple(self.model.body(i).name for i in range(1, self.model.nbody))
        self.stroke = float(self.model.actuator("gripper").ctrlrange[1])
        # Six hinges are followed by two mirrored slides.
        self.ranges = self.model.jnt_range[:6]
        self.home = self._joints(settings["home_rad"])
        envelope = np.column_stack((np.maximum(self.ranges[:, 0], NOMINAL[:, 0]),
                                    np.minimum(self.ranges[:, 1], NOMINAL[:, 1])))
        super().__init__(settings["telemetry_port"], settings["joint_mapping"], envelope, tr)
        self.calibration = Calibration(settings["calibration"], envelope, tr)

    def to_damiao(self, joints, opening):
        return self.calibration.to_damiao(joints, opening)

    def from_damiao(self, positions_rad):
        return self.calibration.from_damiao(positions_rad)

    def info(self):
        return {
            "model": "B601-DM", "profile": PROFILE, "base_frame": "base_link", "tool_frame": "tool0",
            "frames": list(self.frames), "joints": list(JOINTS),
            "limits_rad": self.ranges.tolist(), "motor_envelope_rad": self.limits.tolist(),
            "zero_rad": self.model.qpos0[:6].tolist(), "home_rad": self.home.tolist(),
            "finger_joints": list(FINGERS), "finger_travel_m": self.stroke,
            "joint_speed_rad_s": self.speed, "joint_accel_rad_s2": self.accel,
            "opening_speed_s": self.opening_speed, "mapping_configured": bool(self.keys),
            "telemetry_enabled": bool(self.port), "calibration_configured": self.calibration.configured,
        }

    def _joints(self, joints):
        values = _vector(joints, "joints", 6)
        for name, value, limits in zip(JOINTS, values, self.ranges):
            _between(value, name, *limits)
        return values

    def _travel(self, opening):
        return self.stroke * _between(opening, "opening", 0, 1)

    def _data(self, joints, opening):
        data = mj.MjData(self.model)
        data.qpos[:6] = self._joints(joints)
        data.qpos[6:] = self._travel(opening)
        mj.mj_forward(self.model, data)
        return data

    def fk(self, joints, frame='tool0', opening=0.0):
        if not isinstance(frame, str) or frame not in self.frames:
            raise ValueError(tr("frame", frame))
        return _pose(self._data(joints, opening).body(frame))

    def ik(self, xyz_m, quat_xyzw=None, seed=None):
        xyz = _vector(xyz_m, "xyz_m", 3)
        for value in xyz:
            _between(value, "xyz_m", -1000, 1000)
        initial = self.home if seed is None else self._joints(seed)
        rotation = None
        if quat_xyzw is not None:
            quat = _vector(quat_xyzw, "quat_xyzw", 4)
            if abs(math.hypot(*quat) - 1) > 1e-5:
                raise ValueError(tr("quaternion"))
            rotation = Rotation.from_quat(quat)
        data = mj.MjData(self.model)
        tcp = data.body("tool0")

        def residual(q):
            data.qpos[:6] = q
            mj.mj_kinematics(self.model, data)
            delta = tcp.xpos - xyz
            if rotation is None:
                return delta
            current = Rotation.from_quat(tcp.xquat[[1, 2, 3, 0]])
            # Balance translation and rotation with a 0.2 m moment arm.
            return np.r_[delta, .2 * (rotation * current.inv()).as_rotvec()]

        best = None
        # Try the requested branch first. A folded seed can be singular at a joint stop.
        for guess in (initial, self.ranges.mean(axis=1)):
            solution = least_squares(residual, guess, bounds=self.ranges.T, max_nfev=120, gtol=1e-12)
            distance = float(np.linalg.norm(solution.fun[:3]))
            angle = float(np.linalg.norm(solution.fun[3:]) / .2)
            result = {
                "converged": distance <= 1e-5 and angle <= 1e-4, "joints_rad": solution.x.tolist(),
                "position_error_m": distance, "orientation_error_rad": angle if rotation is not None else None,
            }
            if result["converged"]:
                return result
            if best is None or solution.cost < best[0]:
                best = solution.cost, result
        return best[1]

    def _contacts(self, data):
        # A single overlap can produce many contact points. Keep its deepest one.
        depths = {}
        for contact in data.contact:
            if contact.dist < 0:
                pair = tuple(sorted(self.model.body(self.model.geom_bodyid[i]).name for i in contact.geom))
                depths[pair] = max(depths.get(pair, 0.), -float(contact.dist))
        return [{"bodies": list(pair), "depth_m": depth} for pair, depth in depths.items()]

    def diagnostics(self, joints, opening=0.0):
        data = self._data(joints, opening)
        jac = np.empty((6, self.model.nv))
        mj.mj_jacBody(self.model, data, jac[:3], jac[3:], self.model.body("tool0").id)
        arm = jac[:, :6]
        return {
            "jacobian": arm.tolist(), "singular_values": np.linalg.svd(arm, compute_uv=False).tolist(),
            "gravity_nm": data.qfrc_bias[:6].tolist(), "contacts": self._contacts(data),
        }

    def targets(self, joints, opening=0.0, instance=''):
        prefix = _prefix(instance)
        travel = self._travel(opening)
        arm = dict(zip((prefix + j for j in JOINTS), self._joints(joints).tolist()))
        return {
            "controls": {**arm, prefix + "gripper": travel},
            "positions": {**arm, **{prefix + j: travel for j in FINGERS}},
        }

    def to_aspire(self, joints, opening):
        values = self._joints(joints).tolist()
        return {
            **dict(zip((name + ".pos" for name in JOINTS), values)),
            "gripper.pos": _between(opening, "opening", 0, 1),
        }

    def from_aspire(self, observation, instance=''):
        # ASPIRE already applied the unit's J6 offset and gripper calibration.
        # Its model angles must never pass through the LeRobot motor conversion.
        try:
            if not isinstance(observation, dict):
                raise ValueError
            if "kind" in observation:
                if (observation["kind"] != "call.end" or observation.get("ok") is not True
                        or observation.get("name") not in ("device.observe", "device.telemetry")
                        or not isinstance(observation.get("result"), dict)):
                    raise ValueError
                observation = observation["result"]
            if "gripper.pos" in observation:
                if "gripper" in observation or any(name in observation for name in JOINTS):
                    raise ValueError
                joints = [observation[name + ".pos"] for name in JOINTS]
                opening = observation["gripper.pos"]
            else:
                rows = [observation[name] for name in (*JOINTS, "gripper")]
                if any(row["alarm"] is not False or type(row["status"]) is not int or row["status"] != 0
                       or type(row["raw_status"]) is not int or row["raw_status"] not in (0, 1)
                       for row in rows):
                    raise ValueError
                joints = [row["position_rad"] for row in rows[:6]]
                opening = rows[6]["opening"]
        except (KeyError, TypeError, ValueError):
            raise ValueError(tr("aspire")) from None
        return self.targets(joints, opening, instance)

    def observe(self, positions, instance=''):
        prefix = _prefix(instance)
        try:
            values = numbers([positions[prefix + j] for j in JOINTS + FINGERS], (8,))
        except (ValueError, TypeError, KeyError, IndexError):
            raise ValueError(tr("positions")) from None
        # A soft stop or a contact can leave measured positions outside command limits.
        data = mj.MjData(self.model)
        data.qpos[:] = values
        mj.mj_kinematics(self.model, data)
        lower, upper = self.model.jnt_range.T
        return {
            **_pose(data.body("tool0")), "joints_rad": values[:6].tolist(), "fingers_m": values[6:].tolist(),
            "opening": float(values[6:].mean() / self.stroke),
            "within_limits": bool(np.all((lower <= values) & (values <= upper))),
        }

    def plan(self, start, goal, opening_start=0.0, opening_goal=0.0, dt_s=0.02, instance=''):
        prefix = _prefix(instance)
        dt = _between(dt_s, "dt_s", .001, .1)
        a, b = self._joints(start), self._joints(goal)
        left, right = self._travel(opening_start), self._travel(opening_goal)
        distance = float(np.max(abs(b - a)))
        # Exact peak first and second derivatives of 10u³ − 15u⁴ + 6u⁵ on [0, 1].
        duration = max(1.875 * distance / self.speed, math.sqrt(10 / math.sqrt(3) * distance / self.accel),
                       1.875 * abs(right - left) / self.stroke / self.opening_speed)
        count = max(1, math.ceil(duration / dt))
        if count > MAX_SAMPLES:
            raise ValueError(tr("samples", MAX_SAMPLES))

        data = mj.MjData(self.model)
        names = [prefix + j for j in (*JOINTS, "gripper")]
        controls = []
        for i in range(count + 1):
            u = i / count
            s = u ** 3 * (10 + u * (6 * u - 15))
            # Keep a stationary axis exactly at its limit, even during gripper-only travel.
            data.qpos[:6] = b if i == count else a + (b - a) * s
            data.qpos[6:] = right if i == count else left + (right - left) * s
            mj.mj_fwdPosition(self.model, data)
            if contacts := self._contacts(data):
                raise ValueError(tr("collision", i, *contacts[0]["bodies"]))
            if i:
                controls.append(dict(zip(names, data.qpos[:7].tolist())))
        return {"duration_s": count * dt, "dt_s": dt, "controls": controls}


create = B601DM
