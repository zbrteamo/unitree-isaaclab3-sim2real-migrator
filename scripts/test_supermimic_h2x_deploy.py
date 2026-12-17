#!/usr/bin/env python3
"""Zero-dependency offline unit tests for audit_supermimic_h2x_deploy.py."""

from __future__ import annotations

import struct
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import audit_supermimic_h2x_deploy as mod

VALID_DEPLOY_YAML = """\
joint_ids_map: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 29, 30, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28]
step_dt: 0.02
stiffness: [220, 284.88, 284.88, 284.88, 78.5, 78.5, 220, 284.88, 284.88, 284.88, 78.5, 78.5, 99.1, 198.2, 198.2, 14.25, 14.25, 99.1, 75.08, 75.08, 75.08, 75.08, 14.25, 14.25, 99.1, 75.08, 75.08, 75.08, 75.08, 14.25, 14.25]
damping: [15, 18.14, 18.14, 18.14, 5, 5, 15, 18.14, 18.14, 18.14, 5, 5, 6.31, 12.62, 12.62, 0.91, 0.91, 6.31, 4.78, 4.78, 4.78, 4.78, 0.91, 0.91, 6.31, 4.78, 4.78, 4.78, 4.78, 0.91, 0.91]
default_joint_pos: [-0.2, 0, 0, 0.4, -0.2, 0, -0.2, 0, 0, 0.4, -0.2, 0, 0, 0, 0, 0, 0, 0.14, 0.25, 0, 1, 0, 0, 0, 0.14, -0.25, 0, 1, 0, 0, 0]
held_joint_ids: [15, 16, 21, 22, 23, 28, 29, 30]

commands: {}
actions:
  JointPositionAction:
    clip: null
    joint_ids: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 17, 18, 19, 20, 24, 25, 26, 27]
    scale: [0.3, 0.27, 0.27, 0.27, 0.42, 0.42, 0.3, 0.27, 0.27, 0.27, 0.42, 0.42, 0.33, 0.33, 0.33, 0.33, 0.22, 0.22, 0.22, 0.33, 0.22, 0.22, 0.22]
    offset: [-0.2, 0, 0, 0.4, -0.2, 0, -0.2, 0, 0, 0.4, -0.2, 0, 0, 0, 0, 0.14, 0.25, 0, 1, 0.14, -0.25, 0, 1]
observations:
  obs:
    projected_gravity: {params: {}, clip: null, scale: null, history_length: 10}
    base_ang_vel: {params: {}, clip: null, scale: null, history_length: 10}
    joint_pos_rel: {params: {}, clip: null, scale: null, history_length: 10}
    joint_vel_rel: {params: {}, clip: null, scale: null, history_length: 10}
    last_action: {params: {}, clip: null, scale: null, history_length: 10}
    track_command: {params: {}, clip: null, scale: null, history_length: 1}
    track_anchor_ori: {params: {}, clip: null, scale: null, history_length: 1}
  time_step:
    track_time_step: {params: {}, clip: null, scale: null, history_length: 1}
"""

def _encode_varint(n: int) -> bytes:
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            break
    return bytes(out)

def _pb_bytes(field_num: int, data: bytes) -> bytes:
    return _encode_varint((field_num << 3) | 2) + _encode_varint(len(data)) + data

def _pb_varint(field_num: int, val: int) -> bytes:
    return _encode_varint((field_num << 3) | 0) + _encode_varint(val)

def _pb_value_info(name: str, dims) -> bytes:
    shape_bytes = b""
    for d in dims:
        if isinstance(d, int):
            dim_msg = _pb_varint(1, d)
        else:
            dim_msg = _pb_bytes(2, str(d).encode("utf-8"))
        shape_bytes += _pb_bytes(1, dim_msg)
    tensor_type = _pb_varint(1, 1) + _pb_bytes(2, shape_bytes)  # FLOAT=1
    type_proto = _pb_bytes(1, tensor_type)
    return _pb_bytes(1, name.encode("utf-8")) + _pb_bytes(2, type_proto)

def _build_synthetic_onnx(
    *,
    obs_dim: int = 1590,
    time_step_dim: int = 1,
    actions_dim: int = 23,
    external_data_loc: str = "",
    metadata_props: dict | None = None,
) -> bytes:
    graph = b""
    graph += _pb_bytes(11, _pb_value_info("obs", [1, obs_dim]))
    graph += _pb_bytes(11, _pb_value_info("time_step", [1, time_step_dim]))
    graph += _pb_bytes(12, _pb_value_info("actions", [1, actions_dim]))
    if external_data_loc:
        entry = _pb_bytes(1, b"location") + _pb_bytes(2, external_data_loc.encode("utf-8"))
        tensor = _pb_bytes(8, b"w0") + _pb_varint(9, 1) + _pb_bytes(13, entry)
        graph += _pb_bytes(5, tensor)
    model = _pb_varint(1, 9) + _pb_bytes(7, graph)
    if metadata_props:
        for mk, mv in metadata_props.items():
            entry = _pb_bytes(1, mk.encode("utf-8")) + _pb_bytes(2, mv.encode("utf-8"))
            model += _pb_bytes(14, entry)
    return model + b"\x00" * 32

VALID_STATE_SUPERMIMIC_CONFIG = """\
virtual_remote_keys: false
FSM:
  _:
    Passive:
      id: 1
    FixStand:
      id: 2
    SuperMimic:
      id: 3
      type: SuperMimic
  SuperMimic_common:
    entry_blend_s: 0.5
    end_state: FixStand
    ref_deviation: {enable: true, grav_z: -0.5, frames: 5, grace_ticks: 25}
    direct_reference_joints: [
      left_shoulder_pitch_joint, left_shoulder_roll_joint, left_shoulder_yaw_joint, left_elbow_joint,
      right_shoulder_pitch_joint, right_shoulder_roll_joint, right_shoulder_yaw_joint, right_elbow_joint,
    ]
    gain_override:
      head_pitch_joint: [100.5, 10.9]
      left_shoulder_pitch_joint: [200.0, 12.0]
  SuperMimic:
    policy: config/policy/supermimic/synthetic_biped_gait_demo/exported/policy_motion.onnx
    motion_file: config/policy/supermimic/synthetic_biped_gait_demo/params/synthetic_biped_gait_demo.npz
    start_frame: 389
    play_frames: 1350
"""

def _valid_state_supermimic_metadata() -> dict:
    return {
        "joint_names": ",".join(mod.H2X_SDK_JOINT_NAMES),
        "joint_stiffness": ",".join(["100.0"] * 31),
        "joint_damping": ",".join(["8.0"] * 31),
        "default_joint_pos": ",".join(["0.0"] * 31),
        "action_scale": ",".join(["0.25"] * 23),
    }

def _make_npy(descr: str, shape, payload: bytes, fortran_order: bool = False) -> bytes:
    hdr = f"{{'descr': '{descr}', 'fortran_order': {fortran_order!r}, 'shape': {shape!r}, }}".encode("latin1")
    pad_len = (16 - ((10 + len(hdr) + 1) % 16)) % 16
    hdr = hdr + b" " * pad_len + b"\n"
    return b"\x93NUMPY\x01\x00" + struct.pack("<H", len(hdr)) + hdr + payload

def _write_synthetic_npz(
    path: Path,
    *,
    frames: int = 12,
    dof: int = 31,
    dtype: str = "<f4",
    fps: float = 50.0,
    bad_quat: bool = False,
    fortran_quat: bool = False,
) -> None:
    fmt_char = "f" if dtype == "<f4" else "d"
    pos_bytes = struct.pack(f"<{frames * 3}{fmt_char}", *([0.0] * (frames * 3)))
    q_one = (0.0, 0.0, 0.0, 0.0) if bad_quat else (1.0, 0.0, 0.0, 0.0)
    if fortran_quat:
        col_major = [q_one[0]] * frames + [q_one[1]] * frames + [q_one[2]] * frames + [q_one[3]] * frames
        quat_bytes = struct.pack(f"<{frames * 4}{fmt_char}", *col_major)
    else:
        quat_bytes = struct.pack(f"<{frames * 4}{fmt_char}", *(list(q_one) * frames))
    jpos_bytes = struct.pack(f"<{frames * dof}{fmt_char}", *([0.0] * (frames * dof)))
    jvel_bytes = struct.pack(f"<{frames * dof}{fmt_char}", *([0.0] * (frames * dof)))
    fps_bytes = struct.pack("<f", fps)

    with zipfile.ZipFile(path, "w") as zf:
        zf.writestr("root_pos_w.npy", _make_npy(dtype, (frames, 3), pos_bytes))
        zf.writestr("root_quat_w.npy", _make_npy(dtype, (frames, 4), quat_bytes, fortran_order=fortran_quat))
        zf.writestr("joint_pos.npy", _make_npy(dtype, (frames, dof), jpos_bytes))
        zf.writestr("joint_vel.npy", _make_npy(dtype, (frames, dof), jvel_bytes))
        zf.writestr("fps.npy", _make_npy("<f4", (), fps_bytes))

class TestSuperMimicH2XDeployAuditor(unittest.TestCase):
    def _build_valid_bundle(self, tmp: Path) -> Path:
        pdir = tmp / "synthetic_biped_gait_demo"
        (pdir / "params").mkdir(parents=True)
        (pdir / "exported").mkdir(parents=True)
        (pdir / "params" / "deploy.yaml").write_text(VALID_DEPLOY_YAML, encoding="utf-8")
        (pdir / "exported" / "policy.onnx").write_bytes(_build_synthetic_onnx())
        _write_synthetic_npz(pdir / "params" / "synthetic_biped_gait_demo.npz")
        return pdir

    def test_01_valid_full_bundle_passes(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            res = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertTrue(res["passed"], res)
            self.assertEqual(res["deploy_yaml"]["computed_obs_dim"], 1590)
            self.assertEqual(res["onnx"]["inputs"]["obs"], [1, 1590])
            self.assertEqual(res["onnx"]["outputs"][0]["dims"], [1, 23])

    def test_02_head_motor_slot_miswiring_fails_closed(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            bad_yaml = VALID_DEPLOY_YAML.replace("14, 29, 30, 15,", "14, 15, 16, 29,")
            (pdir / "params" / "deploy.yaml").write_text(bad_yaml, encoding="utf-8")
            res = mod.audit_supermimic_h2x(policy_dir=pdir, yaml_only=True)
            self.assertFalse(res["passed"])
            self.assertTrue(any("head joints" in e.lower() or "bijection" in e.lower() for e in res["errors"]))

    def test_03_ctrl_and_held_joint_overlap_fails_closed(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            bad_yaml = VALID_DEPLOY_YAML.replace("held_joint_ids: [15, 16,", "held_joint_ids: [14, 16,")
            (pdir / "params" / "deploy.yaml").write_text(bad_yaml, encoding="utf-8")
            res = mod.audit_supermimic_h2x(policy_dir=pdir, yaml_only=True)
            self.assertFalse(res["passed"])
            self.assertTrue(any("overlap" in e.lower() for e in res["errors"]))

    def test_04_wrong_history_length_breaks_1590_obs_dim(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            bad_yaml = VALID_DEPLOY_YAML.replace("last_action: {params: {}, clip: null, scale: null, history_length: 10}",
                                                 "last_action: {params: {}, clip: null, scale: null, history_length: 5}")
            (pdir / "params" / "deploy.yaml").write_text(bad_yaml, encoding="utf-8")
            res = mod.audit_supermimic_h2x(policy_dir=pdir, yaml_only=True)
            self.assertFalse(res["passed"])
            self.assertTrue(any("history_length" in e for e in res["errors"]))

    def test_05_onnx_obs_dim_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            (pdir / "exported" / "policy.onnx").write_bytes(_build_synthetic_onnx(obs_dim=910))
            res = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertFalse(res["passed"])
            self.assertTrue(any("1590" in e for e in res["errors"]))

    def test_06_onnx_missing_external_data_rejected_and_present_passes(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            (pdir / "exported" / "policy.onnx").write_bytes(
                _build_synthetic_onnx(external_data_loc="policy.onnx.data")
            )
            res_miss = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertFalse(res_miss["passed"])
            self.assertTrue(any("policy.onnx.data" in e for e in res_miss["errors"]))

            (pdir / "exported" / "policy.onnx.data").write_bytes(b"\x01\x02\x03\x04")
            res_ok = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertTrue(res_ok["passed"], res_ok)

    def test_07_git_lfs_pointer_onnx_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            (pdir / "exported" / "policy.onnx").write_text(
                "version https://git-lfs.github.com/spec/v1\noid sha256:abc\nsize 48242706\n",
                encoding="utf-8",
            )
            res = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertFalse(res["passed"])
            self.assertTrue(any("git lfs" in e.lower() for e in res["errors"]))

    def test_08_npz_float64_rejected_for_cpp_as_float(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            _write_synthetic_npz(pdir / "params" / "synthetic_biped_gait_demo.npz", dtype="<f8")
            res = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertFalse(res["passed"])
            self.assertTrue(any("float32" in e for e in res["errors"]))

    def test_09_npz_wrong_dof_and_fps_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            _write_synthetic_npz(pdir / "params" / "synthetic_biped_gait_demo.npz", dof=29, fps=30.0)
            res = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertFalse(res["passed"])
            self.assertTrue(any("[N, 31]" in e for e in res["errors"]))
            self.assertTrue(any("fps=30.0" in e for e in res["errors"]))

    def test_10_npz_zero_norm_quaternion_rejected_and_cli_exit_code(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            _write_synthetic_npz(pdir / "params" / "synthetic_biped_gait_demo.npz", bad_quat=True)
            rc = mod.main(["--policy-dir", str(pdir)])
            self.assertEqual(rc, 1)

    def test_11_npz_fortran_order_root_quat_passes(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = self._build_valid_bundle(Path(td))
            _write_synthetic_npz(pdir / "params" / "synthetic_biped_gait_demo.npz", fortran_quat=True)
            res = mod.audit_supermimic_h2x(policy_dir=pdir)
            self.assertTrue(res["passed"], res)
            self.assertTrue(res["motion_npz"]["arrays"]["root_quat_w"]["fortran_order"])

    def test_12_v121_clean_state_supermimic_config_and_onnx_metadata_passes(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            cfg = root / "config.yaml"
            onnx_p = root / "policy_motion.onnx"
            cfg.write_text(VALID_STATE_SUPERMIMIC_CONFIG, encoding="utf-8")
            onnx_p.write_bytes(_build_synthetic_onnx(metadata_props=_valid_state_supermimic_metadata()))
            res = mod.audit_supermimic_h2x(config_yaml=cfg, onnx_path=onnx_p)
            self.assertTrue(res["passed"], res)
            self.assertEqual(res["mode"], "state_supermimic_9cbbefdbbd")
            self.assertEqual(res["config_yaml"]["supermimic_states_count"], 1)
            self.assertEqual(res["onnx"]["metadata_props"]["action_scale_count"], 23)

    def test_13_v121_duplicate_supermimic_common_block_fails_closed(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = Path(td) / "config.yaml"
            dup_block = "\n  SuperMimic_common:\n    entry_blend_s: 0.5\n    ref_deviation: {enable: true, grav_z: -0.5, frames: 5, grace_ticks: 25}\n"
            cfg.write_text(VALID_STATE_SUPERMIMIC_CONFIG + dup_block, encoding="utf-8")
            res = mod.audit_supermimic_h2x(config_yaml=cfg)
            self.assertFalse(res["passed"])
            self.assertTrue(any("Duplicate YAML key 'FSM.SuperMimic_common'" in e for e in res["errors"]))

    def test_14_v121_direct_reference_held_joint_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = Path(td) / "config.yaml"
            bad = VALID_STATE_SUPERMIMIC_CONFIG.replace("left_elbow_joint", "head_pitch_joint")
            cfg.write_text(bad, encoding="utf-8")
            res = mod.audit_supermimic_h2x(config_yaml=cfg)
            self.assertFalse(res["passed"])
            self.assertTrue(any("not a policy joint" in e for e in res["errors"]))

    def test_15_v121_bad_gain_override_joint_and_tuple_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = Path(td) / "config.yaml"
            bad = VALID_STATE_SUPERMIMIC_CONFIG.replace("head_pitch_joint: [100.5, 10.9]", "bogus_joint: [100.5, -1.0]")
            cfg.write_text(bad, encoding="utf-8")
            res = mod.audit_supermimic_h2x(config_yaml=cfg)
            self.assertFalse(res["passed"])
            self.assertTrue(any("unknown H2X SDK joint 'bogus_joint'" in e for e in res["errors"]))
            self.assertTrue(any("[kp > 0, kd > 0]" in e for e in res["errors"]))

    def test_16_v121_invalid_ref_deviation_grav_z_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = Path(td) / "config.yaml"
            bad = VALID_STATE_SUPERMIMIC_CONFIG.replace("grav_z: -0.5", "grav_z: 0.2")
            cfg.write_text(bad, encoding="utf-8")
            res = mod.audit_supermimic_h2x(config_yaml=cfg)
            self.assertFalse(res["passed"])
            self.assertTrue(any("ref_deviation.grav_z" in e for e in res["errors"]))

    def test_17_v121_onnx_metadata_missing_or_wrong_scale_len_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            cfg = root / "config.yaml"
            onnx_p = root / "policy_motion.onnx"
            cfg.write_text(VALID_STATE_SUPERMIMIC_CONFIG, encoding="utf-8")
            bad_meta = _valid_state_supermimic_metadata()
            bad_meta["action_scale"] = ",".join(["0.25"] * 31)  # must be 23, not 31
            onnx_p.write_bytes(_build_synthetic_onnx(metadata_props=bad_meta))
            res = mod.audit_supermimic_h2x(config_yaml=cfg, onnx_path=onnx_p)
            self.assertFalse(res["passed"])
            self.assertTrue(any("action_scale" in e and "23" in e for e in res["errors"]))

    def test_18_v121_cli_catches_duplicate_key_exit_code_1(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = Path(td) / "config.yaml"
            cfg.write_text(
                VALID_STATE_SUPERMIMIC_CONFIG + "\n  SuperMimic_common:\n    entry_blend_s: 0.5\n",
                encoding="utf-8",
            )
            rc = mod.main(["--config-yaml", str(cfg)])
            self.assertEqual(rc, 1)

if __name__ == "__main__":
    unittest.main(verbosity=2)
