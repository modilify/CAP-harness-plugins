# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Regenerate R1-7A high-precision visual meshes (from SDK STEP) and lightweight
convex collision meshes, registered strictly to the ground-truth URDF link frames.

Usage:
    uv run --no-project --with cascadio --with trimesh --with numpy --with scipy --with rtree \
        python r1_7a/tools/step_meshes.py <SDK root>
"""

import argparse
import io
import json
import tarfile
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

PLUGIN = Path(__file__).resolve().parents[1]
REPO = PLUGIN.parent
LINKS = ["base_link", *(f"Link{i}" for i in range(1, 8))]

# STEP assembly part names mapped to URDF links.
STEP_LINK_PARTS = {
    "base_link": ["简化模型固定底座注塑版6.16(1)", "简化模型1号电机"],
    "Link1": ["J1^简化模型机械臂-壁厚2mm"],
    "Link2": ["J2^简化模型机械臂-壁厚2mm"],
    "Link3": ["J3^简化模型机械臂-壁厚2mm"],
    "Link4": ["J4^简化模型机械臂-壁厚2mm"],
    "Link5": ["J5^简化模型机械臂-壁厚2mm"],
    "Link6": ["J6^简化模型机械臂-壁厚2mm"],
}

# SolidWorks Y-up assembly frame -> URDF Z-up link frame (verified across all links).
R_CAD_TO_URDF = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
MIRROR_X = np.diag([-1.0, 1.0, 1.0])


def kabsch(A: np.ndarray, B: np.ndarray):
    """Best proper rigid transform (R, t) such that A @ R.T + t ≈ B."""
    ca = A.mean(axis=0)
    cb = B.mean(axis=0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    t = cb - ca @ R.T
    return R, t


def icp(src_pts: np.ndarray, dst_pts: np.ndarray, init_R: np.ndarray, init_t: np.ndarray, iters=40):
    dst_tree = cKDTree(dst_pts)
    R, t = init_R.copy(), init_t.copy()
    pts = src_pts @ R.T + t
    prev = float("inf")
    for _ in range(iters):
        dists, idx = dst_tree.query(pts)
        thresh = max(float(np.median(dists)) * 3.0, 0.002)
        mask = dists <= thresh
        if mask.sum() < 20:
            mask = np.ones(len(dists), dtype=bool)
        dR, dt = kabsch(pts[mask], dst_pts[idx[mask]])
        R = dR @ R
        t = dt + t @ dR.T
        pts = src_pts @ R.T + t
        rms = float(np.sqrt(np.mean(dists**2)))
        if abs(prev - rms) < 1e-7:
            break
        prev = rms
    return R, t


def exact_surface_metrics(aligned: trimesh.Trimesh, urdf_mesh: trimesh.Trimesh, count=800):
    a_pts, _ = trimesh.sample.sample_surface(aligned, count, seed=1)
    u_pts, _ = trimesh.sample.sample_surface(urdf_mesh, count, seed=2)
    _, d_au, _ = trimesh.proximity.closest_point(urdf_mesh, a_pts)
    _, d_ua, _ = trimesh.proximity.closest_point(aligned, u_pts)
    rms = float(max(np.sqrt(np.mean(d_au**2)), np.sqrt(np.mean(d_ua**2))))
    p95 = float(max(np.percentile(d_au, 95), np.percentile(d_ua, 95)))
    max_d = float(max(d_au.max(), d_ua.max()))
    return rms, p95, max_d


def register_rigid(step_mesh: trimesh.Trimesh, urdf_mesh: trimesh.Trimesh, seed=42):
    rng = np.random.default_rng(seed)
    src_pts, _ = trimesh.sample.sample_surface(step_mesh, 2200, seed=int(rng.integers(1e9)))
    dst_pts, _ = trimesh.sample.sample_surface(urdf_mesh, 3200, seed=int(rng.integers(1e9)))
    t0 = urdf_mesh.bounds.mean(axis=0) - step_mesh.bounds.mean(axis=0) @ R_CAD_TO_URDF.T
    R, t = icp(src_pts, dst_pts, R_CAD_TO_URDF, t0, iters=40)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    aligned = step_mesh.copy()
    aligned.apply_transform(T)
    return aligned


def mirror_to_left(right_aligned: trimesh.Trimesh, right_urdf: trimesh.Trimesh, left_urdf: trimesh.Trimesh):
    """Exact X-plane mirror + center translation from right URDF frame to left URDF frame."""
    left_mesh = right_aligned.copy()
    T = np.eye(4)
    T[:3, :3] = MIRROR_X
    r_center = right_urdf.bounds.mean(axis=0)
    l_center = left_urdf.bounds.mean(axis=0)
    T[:3, 3] = l_center - r_center @ MIRROR_X.T
    left_mesh.apply_transform(T)
    return left_mesh


def load_step_scene(step_bytes: bytes, tol_linear: float, tol_angular: float, tol_relative=True):
    import cascadio

    glb = cascadio.to_glb_bytes(
        step_bytes,
        tol_linear=tol_linear,
        tol_angular=tol_angular,
        tol_relative=tol_relative,
        merge_primitives=True,
    )
    return trimesh.load(io.BytesIO(glb), file_type="glb", force="scene")


def extract_link_mesh(scene: trimesh.Scene, part_names: list[str]) -> trimesh.Trimesh:
    meshes = []
    for node_name in scene.graph.nodes_geometry:
        tf, gname = scene.graph[node_name]
        if gname in part_names:
            m = scene.geometry[gname].copy()
            m.apply_transform(tf)
            meshes.append(m)
    if len(meshes) != len(part_names):
        found = [scene.graph[n][1] for n in scene.graph.nodes_geometry]
        raise RuntimeError(f"Expected {part_names}, found subset in {found}")
    return trimesh.util.concatenate(meshes) if len(meshes) > 1 else meshes[0]


def clean_mesh(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    m = mesh.copy()
    m.update_faces(m.nondegenerate_faces(height=1e-9))
    m.update_faces(m.unique_faces())
    m.remove_unreferenced_vertices()
    return m


def load_urdf_stls(urdf_tar: Path):
    out = {}
    with tarfile.open(urdf_tar) as ar:
        for side, prefix in (("right", "R1_Robotic_Arm_R_"), ("left", "R1_Robotic_Arm_L_")):
            for link in LINKS:
                (member,) = [
                    m
                    for m in ar.getmembers()
                    if m.name.startswith(prefix) and m.name.endswith(f"/meshes/{link}.STL")
                ]
                out[(side, link)] = trimesh.load(
                    io.BytesIO(ar.extractfile(member).read()), file_type="stl", force="mesh"
                )
    return out


def generate(sdk_root: Path):
    step_path = sdk_root / "step" / "R1-7A机械臂_简化模型_0928.STEP"
    urdf_tar = sdk_root / "urdf" / "URDF_R1-7A.tar.gz"
    step_bytes = step_path.read_bytes()
    urdf = load_urdf_stls(urdf_tar)

    print("Tessellating STEP (coarse B-Rep pass for base_link)...")
    scene_base = load_step_scene(step_bytes, tol_linear=0.12, tol_angular=0.95, tol_relative=True)
    print("Tessellating STEP (balanced visual pass)...")
    scene_main = load_step_scene(step_bytes, tol_linear=0.03, tol_angular=0.45, tol_relative=True)
    print("Tessellating STEP (high-curvature pass for Link1/Link6)...")
    scene_fine = load_step_scene(step_bytes, tol_linear=0.004, tol_angular=0.12, tol_relative=True)

    fine_links = {"Link1", "Link6"}
    report = {}

    for link in LINKS:
        scene = (
            scene_base
            if link == "base_link"
            else scene_fine
            if link in fine_links
            else scene_main
        )
        ur = urdf[("right", link)]
        ul = urdf[("left", link)]

        if link == "Link7":
            # STEP's two wrist halves differ from the URDF wrist flange geometry (1.6-3.0 mm RMS).
            # Keep the exact URDF Link7 visual shell (4,808/4,896 faces, 0.000 mm frame error)
            # paired with a lightweight convex-hull collision mesh.
            right_mesh = ur.copy()
            left_mesh = ul.copy()
            source = "urdf"
        else:
            raw = clean_mesh(extract_link_mesh(scene, STEP_LINK_PARTS[link]))
            right_mesh = register_rigid(raw, ur)
            left_mesh = mirror_to_left(right_mesh, ur, ul)
            source = "step"

        for side, mesh, u in (("right", right_mesh, ur), ("left", left_mesh, ul)):
            rms, p95, max_d = exact_surface_metrics(mesh, u, count=800)
            # Build lightweight convex collision hull from ground-truth aligned geometry.
            hull = mesh.convex_hull
            vis_path = PLUGIN / side / "visual" / f"{link}.stl"
            col_path = PLUGIN / side / "collision" / f"{link}_col.stl"
            vis_path.parent.mkdir(parents=True, exist_ok=True)
            col_path.parent.mkdir(parents=True, exist_ok=True)
            mesh.export(vis_path, file_type="stl")
            hull.export(col_path, file_type="stl")

            entry = {
                "source": source,
                "urdf_faces": len(u.faces),
                "visual_faces": len(mesh.faces),
                "collision_faces": len(hull.faces),
                "rms_mm": round(rms * 1000, 4),
                "p95_mm": round(p95 * 1000, 4),
                "max_mm": round(max_d * 1000, 4),
            }
            report[f"{side}/{link}"] = entry
            print(
                f"  {side:5s}/{link:10s} [{source}] urdf={entry['urdf_faces']:6d} "
                f"vis={entry['visual_faces']:6d} col={entry['collision_faces']:4d} "
                f"rms={entry['rms_mm']:.3f}mm p95={entry['p95_mm']:.3f}mm max={entry['max_mm']:.3f}mm"
            )

    out_report = REPO / "output" / "r1-7a-diagnostics" / "step-mesh-report.json"
    out_report.parent.mkdir(parents=True, exist_ok=True)
    out_report.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    for side in ("right", "left"):
        vis_sum = sum(report[f"{side}/{l}"]["visual_faces"] for l in LINKS)
        col_sum = sum(report[f"{side}/{l}"]["collision_faces"] for l in LINKS)
        urdf_sum = sum(report[f"{side}/{l}"]["urdf_faces"] for l in LINKS)
        print(f"TOTAL {side}: urdf={urdf_sum} -> visual={vis_sum}, collision={col_sum}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdk", type=Path)
    generate(parser.parse_args().sdk)
