#!/usr/bin/env python3
"""Unit tests for unitree-isaaclab3-sim2real-migrator v1.1.0 (zero external deps)."""

from __future__ import annotations

import struct
import tempfile
import unittest
import zipfile
from pathlib import Path
from typing import Dict, Sequence, Tuple

from audit_isaaclab3_branch_and_deploy import (
    ROBOT_SPECS,
    audit_isaaclab3_workspace,
    main as isaaclab3_main,
)
from audit_npz_quat_order import audit_npz, main as npz_main
from preflight_onnxruntime_and_eigen import main as preflight_main, scan_unitree_rl_lab_clone


def _encode_npy_string_scalar(value: str) -> bytes:
    encoded = value.encode("utf-32le")
    n_chars = len(value)
    header = f"{{'descr': '<U{n_chars}', 'fortran_order': False, 'shape': (), }}"
    return _pack_npy(header, encoded)


def _encode_npy_f32_array(shape: Tuple[int, ...], flat_vals: Sequence[float]) -> bytes:
    header = f"{{'descr': '<f4', 'fortran_order': False, 'shape': {shape!r}, }}"
    payload = struct.pack(f"<{len(flat_vals)}f", *flat_vals)
    return _pack_npy(header, payload)


def _pack_npy(header_dict_str: str, payload: bytes) -> bytes:
    header_bytes = header_dict_str.encode("latin1") + b"\n"
    pad_len = (16 - ((10 + len(header_bytes)) % 16)) % 16
    header_bytes = header_bytes[:-1] + (b" " * pad_len) + b"\n"
    return b"\x93NUMPY\x01\x00" + struct.pack("<H", len(header_bytes)) + header_bytes + payload


def _write_npz(path: Path, arrays: Dict[str, bytes]) -> None:
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for key, raw in arrays.items():
            zf.writestr(f"{key}.npy", raw)


def _scaffold_valid_robot(root: Path, robot: str, include_onnx_data: bool = True) -> None:
    spec = ROBOT_SPECS[robot]
    task_file = root / spec["task_init_rel"]
    task_file.parent.mkdir(parents=True, exist_ok=True)
    lines = [f'gym.register(id="{tid}")' for tid in spec["expected_tasks"]]
    task_file.write_text("\n".join(lines) + "\n", encoding="utf-8")

    ddir = root / spec["deploy_dir_rel"]
    (ddir / "config/policy/velocity/v0/params").mkdir(parents=True, exist_ok=True)
    (ddir / "config/policy/velocity/v0/exported").mkdir(parents=True, exist_ok=True)
    (ddir / "CMakeLists.txt").write_text("cmake_minimum_required(VERSION 3.16)\n", encoding="utf-8")
    (ddir / "config/config.yaml").write_text("policy_dir: policy/velocity/v0\n", encoding="utf-8")
    (ddir / "config/policy/velocity/v0/exported/policy.onnx").write_bytes(b"ONNX")
    if include_onnx_data:
        (ddir / "config/policy/velocity/v0/exported/policy.onnx.data").write_bytes(b"WEIGHTS")

    jmap = list(range(spec["joint_ids_len"]))
    stiff = [40.0] * spec["motor_gain_len"]
    damp = [2.0] * spec["motor_gain_len"]
    dpos = [0.0] * spec["default_pos_len"]
    deploy_yaml = (
        f"joint_ids_map: {jmap}\n"
        f"step_dt: 0.02\n"
        f"stiffness: {stiff}\n"
        f"damping: {damp}\n"
        f"default_joint_pos: {dpos}\n"
        "commands:\n  base_velocity:\n    ranges:\n      lin_vel_x: [-0.5, 1.0]\n"
        "actions:\n  JointPositionAction:\n    scale: 0.25\n"
        "observations:\n  policy:\n    clip: [-100.0, 100.0]\n"
    )
    (ddir / "config/policy/velocity/v0/params/deploy.yaml").write_text(deploy_yaml, encoding="utf-8")


class TestAuditNpzQuatOrder(unittest.TestCase):
    def test_valid_xyzw_isaaclab3_archive_passes(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "g1_walk_v3.npz"
            quats = [0.0, 0.0, 0.0, 1.0, 0.01, -0.02, 0.03, 0.9993]
            _write_npz(
                p,
                {
                    "quat_order": _encode_npy_string_scalar("xyzw"),
                    "body_quat_w": _encode_npy_f32_array((2, 4), quats),
                },
            )
            res = audit_npz(p, expected_order="xyzw")
            self.assertTrue(res["passed"], res)
            self.assertEqual(res["detected_quat_order"], "xyzw")
            self.assertEqual(res["quat_arrays_checked"], 1)

    def test_legacy_npz_missing_quat_order_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "legacy_pre30.npz"
            _write_npz(p, {"body_quat_w": _encode_npy_f32_array((1, 4), [0.0, 0.0, 0.0, 1.0])})
            res = audit_npz(p, expected_order="xyzw")
            self.assertFalse(res["passed"])
            self.assertTrue(any("Missing required `quat_order`" in e for e in res["errors"]))
            self.assertEqual(npz_main(["--npz", str(p)]), 1)

    def test_wxyz_declared_archive_rejected_when_expecting_xyzw(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "legacy_wxyz.npz"
            _write_npz(
                p,
                {
                    "quat_order": _encode_npy_string_scalar("wxyz"),
                    "root_quat": _encode_npy_f32_array((1, 4), [1.0, 0.0, 0.0, 0.0]),
                },
            )
            res = audit_npz(p, expected_order="xyzw")
            self.assertFalse(res["passed"])
            self.assertTrue(any("mismatch" in e.lower() for e in res["errors"]))

    def test_mislabeled_wxyz_data_claiming_xyzw_caught_by_heuristic(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "mislabeled_xyzw.npz"
            _write_npz(
                p,
                {
                    "quat_order": _encode_npy_string_scalar("xyzw"),
                    "body_quat_w": _encode_npy_f32_array((2, 4), [0.999, 0.01, 0.02, 0.03, 0.998, -0.02, 0.01, 0.04]),
                },
            )
            res = audit_npz(p, expected_order="xyzw")
            self.assertFalse(res["passed"])
            self.assertTrue(any("looks like wxyz" in e for e in res["errors"]))

    def test_non_unit_norm_and_nan_quaternions_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "corrupt_quat.npz"
            _write_npz(
                p,
                {
                    "quat_order": _encode_npy_string_scalar("xyzw"),
                    "body_quat_w": _encode_npy_f32_array((2, 4), [0.0, 0.0, 0.0, 2.5, float("nan"), 0.0, 0.0, 1.0]),
                },
            )
            res = audit_npz(p, expected_order="xyzw")
            self.assertFalse(res["passed"])
            self.assertTrue(any("non-finite" in e for e in res["errors"]))
            self.assertTrue(any("unit-norm" in e for e in res["errors"]))


class TestPreflightOnnxRuntimeAndEigen(unittest.TestCase):
    def test_clean_clone_with_versioned_ort_and_materialized_eigen_passes(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "third_party/onnxruntime/lib").mkdir(parents=True)
            (root / "third_party/onnxruntime/lib/libonnxruntime.so.1.22.0").write_bytes(b"ELF")
            (root / "deploy/robots/g1_29dof").mkdir(parents=True)
            (root / "deploy/robots/g1_29dof/CMakeLists.txt").write_text(
                "target_link_libraries(ctrl ${ORT_DIR}/lib/libonnxruntime.so.1.22.0)\n",
                encoding="utf-8",
            )
            (root / "deploy/include").mkdir(parents=True)
            (root / "deploy/include/mimic_obs.hpp").write_text(
                "Eigen::Matrix3f rot = q.toRotationMatrix().transpose();\n",
                encoding="utf-8",
            )
            res = scan_unitree_rl_lab_clone(root)
            self.assertTrue(res["passed"], res)
            self.assertEqual(preflight_main(["--repo-root", str(root)]), 0)

    def test_missing_unversioned_libonnxruntime_so_fails_closed_pr155(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "third_party/onnxruntime-linux-x64-1.22.0/lib").mkdir(parents=True)
            (root / "third_party/onnxruntime-linux-x64-1.22.0/lib/libonnxruntime.so.1.22.0").write_bytes(b"ELF")
            (root / "deploy/robots/go2").mkdir(parents=True)
            (root / "deploy/robots/go2/CMakeLists.txt").write_text(
                "target_link_libraries(go2_ctrl ${ORT_DIR}/lib/libonnxruntime.so)\n",
                encoding="utf-8",
            )
            res = scan_unitree_rl_lab_clone(root)
            self.assertFalse(res["passed"])
            self.assertEqual(len(res["onnxruntime_cmake_issues"]), 1)
            self.assertEqual(preflight_main(["--repo-root", str(root)]), 1)

    def test_dangling_eigen_auto_transpose_fails_closed_pr152(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            (root / "deploy/include").mkdir(parents=True)
            (root / "deploy/include/motion_anchor_ori_b.hpp").write_text(
                "auto rot = anchor_quat.toRotationMatrix().transpose();\n",
                encoding="utf-8",
            )
            res = scan_unitree_rl_lab_clone(root)
            self.assertFalse(res["passed"])
            self.assertEqual(len(res["eigen_ub_issues"]), 1)
            self.assertTrue(any("PR #152" in e for e in res["errors"]))

    def test_empty_directory_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            res = scan_unitree_rl_lab_clone(Path(td))
            self.assertFalse(res["passed"])
            self.assertTrue(any("No CMakeLists.txt or C/C++ files" in e for e in res["errors"]))


class TestAuditIsaacLab3BranchAndDeployV110(unittest.TestCase):
    def test_all_five_isaaclab3_robots_pass(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            for robot in ("g1_29dof", "go2", "r1", "h2", "as2"):
                _scaffold_valid_robot(root, robot, include_onnx_data=True)
            res = audit_isaaclab3_workspace(root)
            self.assertTrue(res["passed"], res)
            self.assertEqual(isaaclab3_main(["--repo-root", str(root)]), 0)

    def test_missing_onnx_external_data_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            _scaffold_valid_robot(root, "as2", include_onnx_data=False)
            res = audit_isaaclab3_workspace(root, robots=("as2",))
            self.assertFalse(res["passed"])
            self.assertTrue(any("policy.onnx.data" in e for e in res["errors"]))
            self.assertEqual(isaaclab3_main(["--repo-root", str(root), "--robots", "as2"]), 1)

    def test_r1_wrong_joint_map_length_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            _scaffold_valid_robot(root, "r1", include_onnx_data=True)
            dy = root / "deploy/robots/r1/config/policy/velocity/v0/params/deploy.yaml"
            # Corrupt joint_ids_map from 24 to 29 (G1 copy-paste mistake)
            txt = dy.read_text(encoding="utf-8").replace(
                f"joint_ids_map: {list(range(24))}",
                f"joint_ids_map: {list(range(29))}",
            )
            dy.write_text(txt, encoding="utf-8")
            res = audit_isaaclab3_workspace(root, robots=("r1",))
            self.assertFalse(res["passed"])
            self.assertTrue(any("joint_ids_map" in e and "expected 24" in e for e in res["errors"]))

    def test_h2_missing_flat_direct_task_id_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            _scaffold_valid_robot(root, "h2", include_onnx_data=True)
            tinit = root / ROBOT_SPECS["h2"]["task_init_rel"]
            tinit.write_text('gym.register(id="Unitree-H2-Velocity")\n', encoding="utf-8")
            res = audit_isaaclab3_workspace(root, robots=("h2",))
            self.assertFalse(res["passed"])
            self.assertTrue(any("Unitree-H2-Velocity-Flat-Direct" in e for e in res["errors"]))

    def test_missing_branch_tasks_on_main_fails_closed(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            res = audit_isaaclab3_workspace(root, robots=("r1", "h2", "as2"))
            self.assertFalse(res["passed"])
            self.assertTrue(any("git checkout isaaclab3.0" in e for e in res["errors"]))

    def test_allow_single_file_onnx_flag_works(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            _scaffold_valid_robot(root, "go2", include_onnx_data=False)
            self.assertEqual(
                isaaclab3_main(["--repo-root", str(root), "--robots", "go2", "--allow-single-file-onnx"]),
                0,
            )


if __name__ == "__main__":
    unittest.main()
