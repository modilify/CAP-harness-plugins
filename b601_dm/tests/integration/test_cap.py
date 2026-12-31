# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Check localization and multi-instance export with CAP Harness."""

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import mujoco as mj
import numpy as np

from runtime.devices import Devices
from runtime.hardware import TransformTree, mjcf
from runtime.launcher._messages import use_language

from b601_dm import driver
from b601_dm.tests.test_model import HOME, PACKAGE


class Integration(unittest.TestCase):
    def test_localized_errors_via_runtime(self):
        loader = Devices()
        self.addCleanup(loader.reload_modules, [])
        node = loader.module(str(driver.__file__)).create({})
        labels = json.loads((PACKAGE / "locales.json").read_text(encoding="utf8"))
        for lang, catalog in labels.items():
            with use_language(lang), self.assertRaises(ValueError) as error:
                node.fk([1])
            self.assertEqual(str(error.exception), catalog["driver.vector"].format("joints", 6))

    def test_exported_arms_move_independently_with_shared_assets(self):
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.dict(os.environ, {"CAP_MODULES": json.dumps({"b601_dm": str(PACKAGE)})}))
        items = [
            {"id": uid, "name": uid, "source": "plugin:b601_dm/arm",
             "xyz": [i, 0, 0], "rpy": [0, 0, i * 0.3]}
            for i, uid in enumerate(("alpha", "beta"))
        ]
        scene = mjcf.build(root, {"version": 2, "instances": items}, export_assets=True)
        self.assertEqual(len(list((root / "models").glob("*.stl"))), scene.model.nmesh // 2)
        for name, pose in TransformTree(scene.assembly).matrices().items():
            np.testing.assert_allclose(scene.data.body(name).xpos, pose[:3, 3], atol=1e-8)
            np.testing.assert_allclose(scene.data.body(name).xmat.reshape(3, 3), pose[:3, :3], atol=1e-8)
        path = root / "scene.xml"
        path.write_text(scene.xml, encoding="utf-8")
        model = mj.MjModel.from_xml_path(str(path))
        data = mj.MjData(model)
        self.assertEqual((model.nu, model.neq, model.ntendon, model.ncam), (14, 2, 2, 0))
        for i, angle in enumerate(HOME, 1):
            data.actuator(f"alpha/joint{i}").ctrl[0] = angle
        data.actuator("alpha/gripper").ctrl[0] = 0.04
        mj.mj_step(model, data, nstep=1000)
        self.assertFalse(data.warning.number.any())
        np.testing.assert_allclose(data.qpos[:8], [*HOME, 0.04, 0.04], atol=1e-6)
        np.testing.assert_allclose(data.qpos[8:], 0, atol=1e-6)
