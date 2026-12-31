# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""R1-7A model checks using the distributable plugin, without a serial device or SDK."""

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np

from runtime.hardware import TransformTree, mjcf

PLUGIN = str(Path(__file__).resolve().parents[2])
POSE = [0.2, 0.35, 0.1, 0.4, 0.16, 0.12, -0.15]
# Link7 transforms at POSE calculated from the original URDF fixed-axis RPY and axes.
TIP = {
    "right": [
        [-0.927186373, 0.269821096, -0.259849969, 0.010017646],
        [0.313331798, 0.938783074, -0.143211467, -0.048464384],
        [0.205301277, -0.214202978, -0.954970402, 0.268973270],
    ],
    "left": [
        [0.927188640, -0.269812397, -0.259850911, -0.010017654],
        [0.313324744, 0.938784336, 0.143218630, -0.048464589],
        [0.205301803, -0.214208407, 0.954969072, 0.268973686],
    ],
}


def arm(name, source, x=0):
    return {
        "id": name,
        "name": name,
        "source": source,
        "xyz": [x, 0, 0],
        "rpy": [0, 0, 0],
    }


class R1Models(unittest.TestCase):
    def setUp(self):
        modules = json.dumps({"r1_7a": PLUGIN})
        self.enterContext(patch.dict(os.environ, CAP_MODULES=modules))
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))

    def test_urdf_frames_limits_and_servo_response(self):
        arms = [
            arm("right", "plugin:r1_7a/right"),
            arm("left", "plugin:r1_7a/left", 1),
        ]
        hardware = {"version": 2, "instances": arms}
        scene = mjcf.build(self.root, hardware)
        model, data = scene.model, scene.data
        self.assertEqual((model.nq, model.nu, model.nmesh, data.ncon), (14, 14, 32, 0))
        positions = {}
        for item in arms:
            name = item["id"]
            meta = scene.models[item["source"]]
            self.assertEqual(meta["root"], "base_link")
            self.assertEqual(meta["actuators"], [f"target_J{i}" for i in range(1, 8)])
            j4 = 3.1415 if name == "right" else 3.1416
            upper = [2.723, 3.1416, 3.491, j4, 2.269, 0.785, 1.571]
            lower = [-2.723, 0, -0.349, 0, -2.269, -0.785, -1.571]
            efforts = [60, 60, 33, 33, 33, 10, 10]
            speeds = [18.7, 18.7, 33.4, 33.4, 33.4, 37.7, 37.7]
            for i, q in enumerate(POSE):
                key = f"{name}/J{i + 1}"
                joint = model.joint(key)
                drive = model.actuator(f"{name}/target_J{i + 1}")
                self.assertEqual(drive.trnid[0], joint.id)
                np.testing.assert_allclose(joint.range, [lower[i], upper[i]])
                np.testing.assert_allclose(drive.ctrlrange, joint.range)
                np.testing.assert_allclose(drive.forcerange, [-efforts[i], efforts[i]])
                self.assertAlmostEqual(joint.user[0], speeds[i])
                positions[key] = data.joint(key).qpos[0] = q
        mj.mj_forward(model, data)
        frames = TransformTree(scene.assembly).matrices(positions)
        for item in arms:
            name = item["id"]
            tip = np.array(TIP[name])
            tip[:, 3] += item["xyz"]
            for body in (name + "/Link7", name + "/mount"):
                actual = data.body(body)
                np.testing.assert_allclose(actual.xpos, tip[:, 3], atol=1e-9)
                np.testing.assert_allclose(actual.xmat, tip[:, :3].ravel(), atol=1e-9)
                np.testing.assert_allclose(frames[body][:3], tip, atol=1e-9)

        mj.mj_resetData(model, data)
        data.ctrl[:] = POSE * 2
        mj.mj_step(model, data, nstep=500)
        self.assertAlmostEqual(data.time, 1)
        self.assertEqual(data.ncon, 0)
        # The simulated servos settle under gravity with a small static load error.
        np.testing.assert_allclose(data.qpos, data.ctrl, atol=0.05)
        np.testing.assert_allclose(data.qvel, 0, atol=1e-4)

    def test_repeated_installation_at_mount_and_portable_export(self):
        parent = arm("a", "plugin:r1_7a/right")
        child = arm("b", parent["source"], 0.6)
        child["parent"] = {"instance": "a", "link": "mount"}
        hardware = {"version": 2, "instances": [child, parent]}
        scene = mjcf.build(self.root, hardware, export_assets=True)
        self.assertEqual(len(list((self.root / "models").glob("*.stl"))), 16)
        xml = self.root / "scene.xml"
        xml.write_text(scene.xml, encoding="utf-8")
        model = mj.MjModel.from_xml_path(str(xml))
        data = mj.MjData(model)
        data.joint("a/J1").qpos[0] = 0.4
        mj.mj_forward(model, data)
        self.assertEqual(data.joint("b/J1").qpos[0], 0)
        self.assertEqual(data.ncon, 0)
        tip = data.body("a/mount")
        np.testing.assert_allclose(
            data.body("b/base_link").xpos,
            tip.xpos + tip.xmat.reshape(3, 3) @ child["xyz"],
        )
