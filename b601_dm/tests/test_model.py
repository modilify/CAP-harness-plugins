# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Check the v1.1 B601-DM model, joint frames and gripper contacts."""

import unittest
from pathlib import Path

import mujoco as mj
import numpy as np


PACKAGE = Path(__file__).resolve().parents[1]
ARM = str(PACKAGE / "arm.xml")
HOME = np.array([0, -0.496069, -0.423466, -0.072602, 0, 0])


class B601Model(unittest.TestCase):
    def test_standard_arm_ends_at_the_parallel_gripper(self):
        model = mj.MjModel.from_xml_path(ARM)
        self.assertEqual(model.ncam, 0)
        self.assertEqual({model.body(i).name for i in range(1, model.nbody)}, {
            "base_link", "link1", "link2", "link3", "link4", "link5", "link6",
            "flange", "gripper_link", "tool0", "gripper_left", "gripper_right",
        })
        self.assertAlmostEqual(sum(model.body_mass), 2.74448091332)
        expected = {model.mesh(i).name + ".stl" for i in range(model.nmesh)}
        self.assertEqual({path.name for path in (PACKAGE / "arm").glob("*.stl")}, expected)

    def test_frames_and_travel(self):
        model = mj.MjModel.from_xml_path(ARM)
        data = mj.MjData(model)
        self.assertEqual((model.nq, model.nu, model.neq), (8, 7, 1))
        joints = [f"joint{i}" for i in range(1, 7)]
        self.assertEqual([model.actuator(i).name for i in range(7)], [*joints, "gripper"])
        limits = [
            [-2.8, 2.8], [-3.14, 0], [-3.14, 0], [-1.87, 1.57],
            [-1.57, 1.57], [-3.14, 3.14], [0, 0.0715], [0, 0.0715],
        ]
        np.testing.assert_allclose(model.jnt_range, limits)
        np.testing.assert_allclose(model.actuator_ctrlrange, limits[:7])
        self.assertTrue(model.actuator_forcelimited.all())
        np.testing.assert_allclose(model.actuator_forcerange[:, 1], [27, 27, 27, 7, 7, 7, 100])

        for amount in np.linspace(0, 1, 31):
            data.qpos[:6] = amount * HOME
            data.qpos[6:] = amount * 0.0715
            mj.mj_forward(model, data)
            self.assertEqual(data.ncon, 0)
        # Independently composed URDF transforms.
        tcp = data.body("tool0")
        np.testing.assert_allclose(tcp.xpos, [0.295410296, 0.000000439, 0.299616789], atol=1e-9)
        data.qpos[:6] = [0.4, -1.1, -1.2, 0.6, 0.3, -0.7]
        mj.mj_forward(model, data)
        np.testing.assert_allclose(tcp.xpos, [0.350408747, 0.089342530, 0.329692301], atol=1e-9)
        np.testing.assert_allclose(tcp.xmat.reshape(3, 3), [
            [0.887288055, 0.386313116, -0.251956511],
            [0.054287495, -0.629967722, -0.774721587],
            [-0.458009579, 0.673723122, -0.579934806],
        ], atol=1e-9)

    def test_pads_close_against_a_20_mm_block_and_reopen(self):
        spec = mj.MjSpec.from_file(ARM)
        # Place a fixed gauge 25 mm behind the TCP at the URDF zero pose.
        spec.worldbody.add_geom(
            name="block", type=mj.mjtGeom.mjGEOM_BOX,
            pos=[0.23531, 0, 0.1917], size=[0.01, 0.01, 0.006],
        )
        model = spec.compile()
        data = mj.MjData(model)
        data.qpos[6:] = 0.02
        mj.mj_step(model, data, nstep=500)
        touching = {model.geom(i).name for contact in data.contact for i in contact.geom}
        self.assertEqual(touching, {"block", "left_pad", "right_pad"})
        np.testing.assert_allclose(data.qpos[6:], 0.01, atol=0.0005)
        data.ctrl[6] = 0.0715
        mj.mj_step(model, data, nstep=500)
        self.assertEqual(data.ncon, 0)
        np.testing.assert_allclose(data.qpos[6:], 0.0715, atol=1e-6)
