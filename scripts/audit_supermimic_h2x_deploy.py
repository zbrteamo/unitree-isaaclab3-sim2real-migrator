#!/usr/bin/env python3
"""Read-only, fail-closed offline deployment auditor for Unitree H2X SuperMimic.

Supports BOTH upstream `unitreerobotics/unitree_rl_mjlab@supermimic` deploy
architectures (zero external dependencies, Python 3.9+ stdlib only):

1. **v1.2.1 `State_SuperMimic` architecture (`9cbbefdbbd`, 2026-12-06 rewrite)**:
   - Recursive indent-aware duplicate YAML sibling-key scanner on
     `deploy/robots/h2x/config/config.yaml` (catches silent-overwrite bugs such
     as duplicate `FSM.SuperMimic_common` blocks at lines 120 & 146).
   - Validates `direct_reference_joints` (must be subset of 23 policy joints,
     never wrists/head per `State_SuperMimic.cpp:237`), `gain_override`
     (`{sdk_joint: [kp, kd]}` with positive finite pairs), `ref_deviation`
     safety thresholds (`grav_z` in `(-1, 0)`, `frames >= 1`, `grace_ticks >= 0`),
     and `State_SuperMimic` ONNX `ModelProto.metadata_props` (field 14:
     `joint_names[31]`, `joint_stiffness[31]`, `joint_damping[31]`,
     `default_joint_pos[31]`, `action_scale[23]`).

2. **Legacy `State_Track` + `deploy.yaml` architecture (`e37cf27829`, 2026-12-05)**:
   - 31-DOF `joint_ids_map` bijection (head 15-16 -> motor slots 29-30; arms
     17-30 -> slots 15-28), positive 31-element stiffness/damping, `step_dt=0.02`.
   - Disjoint 23 CTRL + 8 HELD = 31 partition (`held_joint_ids`).
   - ONNX I/O (`obs=1590`, `time_step=1`, `actions=23`, `.onnx.data` pairing).
   - Reference motion `.npz` contract (`root_pos_w [N,3]`, `root_quat_w [N,4]`,
     `joint_pos [N,31]`, `joint_vel [N,31]` in `<f4` float32, C-order or
     Fortran-order, `N >= 10`, unit-norm quaternions, `fps == 50`).

Returns exit code 0 only when all requested checks pass; fails closed (exit 1)
otherwise.
"""

from __future__ import annotations

import argparse
import ast
import io
import json
import math
import re
import struct
import sys
import zipfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

EXPECTED_TOTAL_DOF = 31
EXPECTED_CTRL_DOF = 23
EXPECTED_HELD_DOF = 8
EXPECTED_STEP_DT = 0.02
EXPECTED_OBS_DIM = 1590
EXPECTED_GOAL_FRAMES = 10
EXPECTED_JOINT_IDS_MAP = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
    12, 13, 14,
    29, 30,
    15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28,
]
EXPECTED_HELD_JOINT_IDS = [15, 16, 21, 22, 23, 28, 29, 30]
EXPECTED_OBS_TERMS: Dict[str, Tuple[int, int]] = {
    # term_name: (per_frame_dim, expected_history_length)
    "projected_gravity": (3, 10),
    "base_ang_vel": (3, 10),
    "joint_pos_rel": (31, 10),
    "joint_vel_rel": (31, 10),
    "last_action": (23, 10),
    "track_command": (620, 1),     # [joint_pos(31), joint_vel(31)] x 10
    "track_anchor_ori": (60, 1),   # rot6d(6) x 10
}
# Verified against unitree_rl_mjlab@9cbbefdbbd deploy/robots/h2x/src/State_SuperMimic.cpp:17-28
H2X_SDK_JOINT_NAMES: Tuple[str, ...] = (
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint", "left_knee_joint",
    "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint", "right_knee_joint",
    "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint",
    "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint", "right_elbow_joint",
    "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
    "head_pitch_joint", "head_yaw_joint",
)
H2X_SDK_JOINT_SET = set(H2X_SDK_JOINT_NAMES)
H2X_HELD_JOINT_NAMES = {
    "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
    "head_pitch_joint", "head_yaw_joint",
}
H2X_POLICY_JOINT_NAMES = H2X_SDK_JOINT_SET - H2X_HELD_JOINT_NAMES
REQUIRED_ONNX_METADATA_KEYS = (
    "joint_names",
    "joint_stiffness",
    "joint_damping",
    "default_joint_pos",
    "action_scale",
)
NUM_RE = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")

def _strip_yaml_comment(line: str) -> str:
    in_single = False
    in_double = False
    for idx, ch in enumerate(line):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            return line[:idx]
    return line

def _extract_bracket_list(raw: str) -> Optional[List[float]]:
    m = re.search(r"\[([^\]]*)\]", raw, flags=re.S)
    if not m:
        return None
    nums = NUM_RE.findall(m.group(1))
    return [float(x) for x in nums]

def _extract_int_list(raw: str) -> Optional[List[int]]:
    vals = _extract_bracket_list(raw)
    if vals is None:
        return None
    out: List[int] = []
    for v in vals:
        if not float(v).is_integer():
            return None
        out.append(int(v))
    return out

def parse_h2x_deploy_yaml(text: str) -> Dict[str, Any]:
    """Deterministic zero-dependency parser for SuperMimic H2X deploy.yaml."""
    lines = [_strip_yaml_comment(ln).rstrip() for ln in text.splitlines()]
    top_blocks: Dict[str, List[str]] = {}
    cur_top: Optional[str] = None
    for ln in lines:
        if not ln.strip():
            continue
        if not ln[0].isspace() and ":" in ln:
            k, rest = ln.split(":", 1)
            cur_top = k.strip()
            top_blocks[cur_top] = [rest.strip()]
        elif cur_top is not None:
            top_blocks[cur_top].append(ln)

    def join_top(key: str) -> str:
        return " ".join(s.strip() for s in top_blocks.get(key, [])).strip()

    parsed: Dict[str, Any] = {
        "top_keys": list(top_blocks.keys()),
        "joint_ids_map": _extract_int_list(join_top("joint_ids_map")),
        "held_joint_ids": _extract_int_list(join_top("held_joint_ids")),
        "stiffness": _extract_bracket_list(join_top("stiffness")),
        "damping": _extract_bracket_list(join_top("damping")),
        "default_joint_pos": _extract_bracket_list(join_top("default_joint_pos")),
        "step_dt": None,
        "action_joint_ids": None,
        "action_scale": None,
        "action_offset": None,
        "obs_groups": {},
    }

    dt_m = NUM_RE.search(join_top("step_dt"))
    if dt_m:
        parsed["step_dt"] = float(dt_m.group(0))

    # Parse actions.JointPositionAction subkeys
    act_lines = top_blocks.get("actions", [])
    act_sub: Dict[str, List[str]] = {}
    cur_sub: Optional[str] = None
    for ln in act_lines[1:]:
        s = ln.strip()
        if not s:
            continue
        indent = len(ln) - len(ln.lstrip())
        if indent >= 4 and ":" in s and not s.startswith("-"):
            sk, srest = s.split(":", 1)
            cur_sub = sk.strip()
            act_sub[cur_sub] = [srest.strip()]
        elif cur_sub is not None and indent >= 4:
            act_sub[cur_sub].append(s)

    if "joint_ids" in act_sub:
        parsed["action_joint_ids"] = _extract_int_list(" ".join(act_sub["joint_ids"]))
    if "scale" in act_sub:
        parsed["action_scale"] = _extract_bracket_list(" ".join(act_sub["scale"]))
    if "offset" in act_sub:
        parsed["action_offset"] = _extract_bracket_list(" ".join(act_sub["offset"]))

    # Parse observations groups & term history_length
    obs_lines = top_blocks.get("observations", [])
    cur_group: Optional[str] = None
    cur_term: Optional[str] = None
    for ln in obs_lines[1:]:
        s = ln.strip()
        if not s:
            continue
        indent = len(ln) - len(ln.lstrip())
        if indent == 2 and s.endswith(":"):
            cur_group = s[:-1].strip()
            parsed["obs_groups"].setdefault(cur_group, {})
            cur_term = None
        elif cur_group is not None and indent >= 4 and ":" in s:
            tk, trest = s.split(":", 1)
            tk = tk.strip()
            trest = trest.strip()
            if indent == 4:
                cur_term = tk
                hm = re.search(r"history_length\s*:\s*(\d+)", trest)
                parsed["obs_groups"][cur_group][cur_term] = int(hm.group(1)) if hm else 1
            elif indent > 4 and cur_term is not None and tk == "history_length":
                hm = re.search(r"\d+", trest)
                if hm:
                    parsed["obs_groups"][cur_group][cur_term] = int(hm.group(0))

    return parsed

def audit_deploy_yaml(yaml_path: Path) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []
    if not yaml_path.is_file():
        return {"passed": False, "errors": [f"Missing deploy.yaml: {yaml_path}"], "warnings": []}

    parsed = parse_h2x_deploy_yaml(yaml_path.read_text(encoding="utf-8", errors="replace"))

    # (a) 31-DOF joint_ids_map & motor gain slots
    jmap = parsed["joint_ids_map"]
    if not isinstance(jmap, list) or len(jmap) != EXPECTED_TOTAL_DOF:
        errors.append(
            f"joint_ids_map must contain {EXPECTED_TOTAL_DOF} integer entries, got "
            f"{len(jmap) if isinstance(jmap, list) else None}"
        )
    else:
        if sorted(jmap) != list(range(EXPECTED_TOTAL_DOF)):
            errors.append("joint_ids_map must be a bijection (permutation) of motor slots 0..30")
        else:
            if jmap[15] != 29 or jmap[16] != 30:
                errors.append(
                    f"H2X head joints (model indices 15, 16) must map to motor slots [29, 30], "
                    f"got [{jmap[15]}, {jmap[16]}]"
                )
            if jmap[17:31] != list(range(15, 29)):
                errors.append(
                    f"H2X arm joints (model indices 17..30) must map to motor slots 15..28, "
                    f"got {jmap[17:31]}"
                )

    for arr_name, require_pos in (("stiffness", True), ("damping", True), ("default_joint_pos", False)):
        arr = parsed[arr_name]
        if not isinstance(arr, list) or len(arr) != EXPECTED_TOTAL_DOF:
            errors.append(
                f"{arr_name} must have {EXPECTED_TOTAL_DOF} entries, got "
                f"{len(arr) if isinstance(arr, list) else None}"
            )
        else:
            if any(not math.isfinite(v) for v in arr):
                errors.append(f"{arr_name} contains NaN/Inf")
            if require_pos and any(v <= 0.0 for v in arr):
                errors.append(f"{arr_name} contains non-positive gain values")

    step_dt = parsed["step_dt"]
    if step_dt is None or abs(step_dt - EXPECTED_STEP_DT) > 1e-4:
        errors.append(f"step_dt must be {EXPECTED_STEP_DT} (50 Hz), got {step_dt}")

    # (b) Strictly disjoint 23 CTRL + 8 HELD = 31 partition
    ctrl_ids = parsed["action_joint_ids"]
    held_ids = parsed["held_joint_ids"]
    if not isinstance(ctrl_ids, list) or len(ctrl_ids) != EXPECTED_CTRL_DOF:
        errors.append(
            f"actions.JointPositionAction.joint_ids must have {EXPECTED_CTRL_DOF} CTRL joints, got "
            f"{len(ctrl_ids) if isinstance(ctrl_ids, list) else None}"
        )
    if not isinstance(held_ids, list) or len(held_ids) != EXPECTED_HELD_DOF:
        errors.append(
            f"held_joint_ids must have {EXPECTED_HELD_DOF} HELD joints, got "
            f"{len(held_ids) if isinstance(held_ids, list) else None}"
        )
    if isinstance(ctrl_ids, list) and isinstance(held_ids, list):
        if len(set(ctrl_ids)) != len(ctrl_ids):
            errors.append("Duplicate entries in actions.JointPositionAction.joint_ids")
        if len(set(held_ids)) != len(held_ids):
            errors.append("Duplicate entries in held_joint_ids")
        overlap = sorted(set(ctrl_ids) & set(held_ids))
        if overlap:
            errors.append(f"CTRL and HELD joints overlap (must be strictly disjoint): {overlap}")
        union = sorted(set(ctrl_ids) | set(held_ids))
        if union != list(range(EXPECTED_TOTAL_DOF)):
            missing = sorted(set(range(EXPECTED_TOTAL_DOF)) - set(union))
            extra = sorted(set(union) - set(range(EXPECTED_TOTAL_DOF)))
            errors.append(
                f"CTRL union HELD must cover 0..30 exactly (missing={missing}, extra={extra})"
            )
        if sorted(held_ids) != EXPECTED_HELD_JOINT_IDS:
            errors.append(
                f"held_joint_ids mismatch: expected {EXPECTED_HELD_JOINT_IDS} "
                f"(head + wrists), got {sorted(held_ids)}"
            )

    for act_arr in ("action_scale", "action_offset"):
        arr = parsed[act_arr]
        if not isinstance(arr, list) or len(arr) != EXPECTED_CTRL_DOF:
            errors.append(
                f"actions.JointPositionAction.{act_arr.replace('action_', '')} must have "
                f"{EXPECTED_CTRL_DOF} entries, got {len(arr) if isinstance(arr, list) else None}"
            )
        elif any(not math.isfinite(v) for v in arr):
            errors.append(f"actions.JointPositionAction.{act_arr.replace('action_', '')} contains NaN/Inf")

    # (c) Observation contract -> obs=1590, time_step=1
    obs_groups = parsed["obs_groups"]
    obs_dim_computed = 0
    if "obs" not in obs_groups:
        errors.append("observations.obs group missing in deploy.yaml")
    else:
        obs_terms = obs_groups["obs"]
        for term, (base_dim, exp_hist) in EXPECTED_OBS_TERMS.items():
            if term not in obs_terms:
                errors.append(f"observations.obs missing required term '{term}'")
            else:
                h = obs_terms[term]
                if h != exp_hist:
                    errors.append(
                        f"observations.obs.{term}.history_length expected {exp_hist}, got {h}"
                    )
                obs_dim_computed += base_dim * h
        if obs_dim_computed != EXPECTED_OBS_DIM and all(t in obs_terms for t in EXPECTED_OBS_TERMS):
            errors.append(f"Computed obs dim {obs_dim_computed} != expected {EXPECTED_OBS_DIM}")

    if "time_step" not in obs_groups or "track_time_step" not in obs_groups.get("time_step", {}):
        errors.append("observations.time_step.track_time_step missing in deploy.yaml")

    return {
        "passed": len(errors) == 0,
        "yaml_path": str(yaml_path),
        "total_dof": len(jmap) if isinstance(jmap, list) else None,
        "ctrl_dof": len(ctrl_ids) if isinstance(ctrl_ids, list) else None,
        "held_dof": len(held_ids) if isinstance(held_ids, list) else None,
        "step_dt": step_dt,
        "computed_obs_dim": obs_dim_computed,
        "errors": errors,
        "warnings": warnings,
    }

# ---------------- Pure-Stdlib ONNX Protobuf Wire Parser ----------------

def _read_varint(buf: bytes, pos: int) -> Tuple[int, int]:
    shift = 0
    val = 0
    while True:
        if pos >= len(buf):
            raise ValueError("Truncated varint in protobuf")
        b = buf[pos]
        pos += 1
        val |= (b & 0x7F) << shift
        if not (b & 0x80):
            return val, pos
        shift += 7
        if shift > 70:
            raise ValueError("Malformed varint in protobuf")

def _iter_proto_fields(buf: bytes):
    pos = 0
    n = len(buf)
    while pos < n:
        tag, pos = _read_varint(buf, pos)
        field_num = tag >> 3
        wire_type = tag & 0x07
        if wire_type == 0:
            val, pos = _read_varint(buf, pos)
            yield field_num, wire_type, val
        elif wire_type == 1:
            if pos + 8 > n:
                raise ValueError("Truncated 64-bit field")
            yield field_num, wire_type, buf[pos:pos + 8]
            pos += 8
        elif wire_type == 2:
            length, pos = _read_varint(buf, pos)
            if pos + length > n:
                raise ValueError("Truncated length-delimited field")
            yield field_num, wire_type, buf[pos:pos + length]
            pos += length
        elif wire_type == 5:
            if pos + 4 > n:
                raise ValueError("Truncated 32-bit field")
            yield field_num, wire_type, buf[pos:pos + 4]
            pos += 4
        else:
            raise ValueError(f"Unsupported protobuf wire type {wire_type}")

def _parse_value_info(buf: bytes) -> Tuple[str, List[Any]]:
    name = ""
    dims: List[Any] = []
    for fnum, wtype, val in _iter_proto_fields(buf):
        if fnum == 1 and wtype == 2:
            name = val.decode("utf-8", errors="replace")
        elif fnum == 2 and wtype == 2:  # TypeProto
            for tfnum, twtype, tval in _iter_proto_fields(val):
                if tfnum == 1 and twtype == 2:  # TypeProto.Tensor
                    for ttf, ttw, ttval in _iter_proto_fields(tval):
                        if ttf == 2 and ttw == 2:  # TensorShapeProto
                            for sf, sw, sval in _iter_proto_fields(ttval):
                                if sf == 1 and sw == 2:  # Dimension
                                    dim_entry: Any = "?"
                                    for df, dw, dval in _iter_proto_fields(sval):
                                        if df == 1 and dw == 0:
                                            dim_entry = int(dval)
                                        elif df == 2 and dw == 2:
                                            dim_entry = dval.decode("utf-8", errors="replace")
                                    dims.append(dim_entry)
    return name, dims

def _parse_tensor_external_locations(buf: bytes) -> Tuple[int, List[str]]:
    data_location = 0
    locs: List[str] = []
    for fnum, wtype, val in _iter_proto_fields(buf):
        if fnum == 9 and wtype == 0:
            data_location = int(val)
        elif fnum == 13 and wtype == 2:  # StringStringEntryProto
            k, v = "", ""
            for ef, ew, ev in _iter_proto_fields(val):
                if ef == 1 and ew == 2:
                    k = ev.decode("utf-8", errors="replace")
                elif ef == 2 and ew == 2:
                    v = ev.decode("utf-8", errors="replace")
            if k == "location" and v:
                locs.append(v)
    return data_location, locs

def inspect_onnx_contract(
    onnx_path: Path,
    *,
    require_state_supermimic_metadata: bool = False,
) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []
    if not onnx_path.is_file():
        return {"passed": False, "errors": [f"Missing ONNX file: {onnx_path}"], "warnings": []}

    raw = onnx_path.read_bytes()
    if len(raw) < 32:
        return {"passed": False, "errors": [f"ONNX file is empty/truncated ({len(raw)} B): {onnx_path}"], "warnings": []}
    if raw.startswith(b"version https://git-lfs.github.com/spec/v1"):
        return {
            "passed": False,
            "errors": [f"ONNX file is an unresolved Git LFS pointer (run git lfs pull or copy model/policy_motion.onnx): {onnx_path}"],
            "warnings": [],
        }

    inputs: Dict[str, List[Any]] = {}
    outputs: List[Tuple[str, List[Any]]] = []
    initializer_names: set = set()
    external_files: set = set()
    metadata_props: Dict[str, str] = {}

    try:
        graph_buf: Optional[bytes] = None
        for fnum, wtype, val in _iter_proto_fields(raw):
            if fnum == 7 and wtype == 2 and graph_buf is None:
                graph_buf = val
            elif fnum == 14 and wtype == 2:  # ModelProto.metadata_props (StringStringEntryProto)
                mk, mv = "", ""
                for mf, mw, mval in _iter_proto_fields(val):
                    if mf == 1 and mw == 2:
                        mk = mval.decode("utf-8", errors="replace")
                    elif mf == 2 and mw == 2:
                        mv = mval.decode("utf-8", errors="replace")
                if mk:
                    metadata_props[mk] = mv
        if graph_buf is None:
            errors.append("ONNX ModelProto missing GraphProto (field 7)")
        else:
            for gf, gw, gval in _iter_proto_fields(graph_buf):
                if gf == 5 and gw == 2:  # initializer TensorProto
                    # Capture name (field 8) and external_data (field 9 / 13)
                    tname = ""
                    for tf, tw, tv in _iter_proto_fields(gval):
                        if tf == 8 and tw == 2:
                            tname = tv.decode("utf-8", errors="replace")
                            break
                    if tname:
                        initializer_names.add(tname)
                    loc_flag, locs = _parse_tensor_external_locations(gval)
                    if loc_flag == 1:
                        for loc in locs:
                            external_files.add(loc)
                elif gf == 11 and gw == 2:  # graph.input
                    iname, idims = _parse_value_info(gval)
                    if iname:
                        inputs[iname] = idims
                elif gf == 12 and gw == 2:  # graph.output
                    oname, odims = _parse_value_info(gval)
                    if oname:
                        outputs.append((oname, odims))
    except Exception as exc:
        errors.append(f"Failed to parse ONNX protobuf structure: {exc}")

    # Filter out initializers that some older opsets mirror into graph.input
    runtime_inputs = {k: v for k, v in inputs.items() if k not in initializer_names}

    if "obs" not in runtime_inputs:
        errors.append(f"ONNX missing required input 'obs' (found inputs: {sorted(runtime_inputs.keys())})")
    else:
        obs_dims = runtime_inputs["obs"]
        last_dim = obs_dims[-1] if obs_dims else None
        if last_dim != EXPECTED_OBS_DIM:
            errors.append(f"ONNX input 'obs' last dimension must be {EXPECTED_OBS_DIM}, got {obs_dims}")

    if "time_step" not in runtime_inputs:
        errors.append(f"ONNX missing required input 'time_step' (found inputs: {sorted(runtime_inputs.keys())})")
    else:
        ts_dims = runtime_inputs["time_step"]
        if ts_dims and isinstance(ts_dims[-1], int) and ts_dims[-1] != 1:
            errors.append(f"ONNX input 'time_step' last dimension must be 1, got {ts_dims}")

    if not outputs:
        errors.append("ONNX graph has no outputs")
    else:
        out0_name, out0_dims = outputs[0]
        if out0_name != "actions":
            warnings.append(f"ONNX output 0 name is '{out0_name}' (SuperMimic H2X expects 'actions')")
        last_out = out0_dims[-1] if out0_dims else None
        if last_out != EXPECTED_CTRL_DOF:
            errors.append(f"ONNX output 0 ('{out0_name}') last dimension must be {EXPECTED_CTRL_DOF}, got {out0_dims}")

    # Validate State_SuperMimic ONNX custom metadata (9cbbefdbbd, State_SuperMimic.cpp:290-304)
    check_meta = require_state_supermimic_metadata or any(k in metadata_props for k in REQUIRED_ONNX_METADATA_KEYS)
    metadata_summary: Optional[Dict[str, Any]] = None
    if check_meta:
        metadata_summary = {"keys_present": sorted(metadata_props.keys())}
        for mk in REQUIRED_ONNX_METADATA_KEYS:
            if mk not in metadata_props:
                errors.append(f"ONNX metadata_props missing required State_SuperMimic key '{mk}'")
        if "joint_names" in metadata_props:
            jnames = [s.strip() for s in metadata_props["joint_names"].split(",") if s.strip()]
            metadata_summary["joint_names_count"] = len(jnames)
            if len(jnames) != EXPECTED_TOTAL_DOF:
                errors.append(f"ONNX metadata joint_names must have {EXPECTED_TOTAL_DOF} entries, got {len(jnames)}")
            elif len(set(jnames)) != EXPECTED_TOTAL_DOF:
                errors.append("ONNX metadata joint_names contains duplicates")
            unknown_j = [j for j in jnames if j not in H2X_SDK_JOINT_SET]
            if unknown_j:
                errors.append(f"ONNX metadata joint_names contains unknown H2X SDK joints: {unknown_j}")
        for mk, exp_len, req_pos in (
            ("joint_stiffness", EXPECTED_TOTAL_DOF, True),
            ("joint_damping", EXPECTED_TOTAL_DOF, True),
            ("default_joint_pos", EXPECTED_TOTAL_DOF, False),
            ("action_scale", EXPECTED_CTRL_DOF, True),
        ):
            if mk in metadata_props:
                raw_items = [s.strip() for s in metadata_props[mk].split(",") if s.strip()]
                try:
                    vals = [float(x) for x in raw_items]
                except ValueError:
                    errors.append(f"ONNX metadata '{mk}' contains non-numeric values")
                    continue
                metadata_summary[f"{mk}_count"] = len(vals)
                if len(vals) != exp_len:
                    errors.append(f"ONNX metadata '{mk}' must have {exp_len} entries, got {len(vals)}")
                elif any(not math.isfinite(v) for v in vals):
                    errors.append(f"ONNX metadata '{mk}' contains NaN/Inf")
                elif req_pos and any(v <= 0.0 for v in vals):
                    errors.append(f"ONNX metadata '{mk}' contains non-positive values")

    # External weight (.onnx.data) pairing check
    sibling_data = onnx_path.with_name(onnx_path.name + ".data")
    for rel_loc in sorted(external_files):
        ext_p = onnx_path.parent / rel_loc
        if not ext_p.is_file() or ext_p.stat().st_size == 0:
            errors.append(f"ONNX references external weight '{rel_loc}' which is missing or empty at {ext_p}")
    if sibling_data.is_file() and sibling_data.stat().st_size == 0:
        errors.append(f"Sibling external weight file is 0 bytes: {sibling_data}")

    return {
        "passed": len(errors) == 0,
        "onnx_path": str(onnx_path),
        "size_bytes": len(raw),
        "inputs": runtime_inputs,
        "outputs": [{"name": n, "dims": d} for n, d in outputs],
        "metadata_props": metadata_summary,
        "external_data_refs": sorted(external_files),
        "errors": errors,
        "warnings": warnings,
    }

# ---------------- v1.2.1 State_SuperMimic config.yaml Auditor (9cbbefdbbd) ----------------

def find_duplicate_yaml_keys(text: str) -> List[Dict[str, Any]]:
    """Indent-aware single-pass scanner detecting duplicate sibling keys within each YAML mapping scope."""
    # Stack entries: (indent, path_tuple, seen_children_dict_of_key_to_line_numbers)
    root_seen: Dict[str, List[int]] = {}
    all_scopes: List[Tuple[Tuple[str, ...], Dict[str, List[int]]]] = [((), root_seen)]
    stack: List[Tuple[int, Tuple[str, ...], Dict[str, List[int]]]] = [(-1, (), root_seen)]
    in_flow_brackets = 0

    for lineno, raw_line in enumerate(text.splitlines(), 1):
        clean = _strip_yaml_comment(raw_line).rstrip()
        if not clean.strip():
            continue
        stripped = clean.lstrip()
        indent = len(clean) - len(stripped)

        if in_flow_brackets > 0:
            in_flow_brackets += stripped.count("[") + stripped.count("{") - stripped.count("]") - stripped.count("}")
            in_flow_brackets = max(0, in_flow_brackets)
            continue

        if stripped.startswith("-"):
            in_flow_brackets += stripped.count("[") + stripped.count("{") - stripped.count("]") - stripped.count("}")
            in_flow_brackets = max(0, in_flow_brackets)
            continue

        m = re.match(r"^([A-Za-z0-9_.-]+)\s*:(.*)$", stripped)
        if m:
            key = m.group(1)
            rest = m.group(2).strip()
            while len(stack) > 1 and stack[-1][0] >= indent:
                stack.pop()
            parent_path, parent_seen = stack[-1][1], stack[-1][2]
            parent_seen.setdefault(key, []).append(lineno)
            # Push new isolated mapping scope if value is empty (nested block)
            if rest == "":
                child_path = parent_path + (key,)
                child_seen: Dict[str, List[int]] = {}
                all_scopes.append((child_path, child_seen))
                stack.append((indent, child_path, child_seen))
            else:
                in_flow_brackets += rest.count("[") + rest.count("{") - rest.count("]") - rest.count("}")
                in_flow_brackets = max(0, in_flow_brackets)

    duplicates: List[Dict[str, Any]] = []
    for scope_path, seen in all_scopes:
        for key, lnos in seen.items():
            if len(lnos) > 1:
                duplicates.append({"path": ".".join(scope_path + (key,)), "lines": lnos})
    return duplicates

def _extract_fsm_blocks(text: str) -> Dict[str, List[str]]:
    """Extract indented blocks under top-level `FSM:` (keeping last occurrence like yaml-cpp)."""
    blocks: Dict[str, List[str]] = {}
    in_fsm = False
    cur_state: Optional[str] = None
    for raw_line in text.splitlines():
        clean = _strip_yaml_comment(raw_line).rstrip()
        if not clean.strip():
            continue
        indent = len(clean) - len(clean.lstrip())
        s = clean.lstrip()
        if indent == 0:
            in_fsm = s.startswith("FSM:")
            cur_state = None
            continue
        if not in_fsm:
            continue
        if indent == 2 and s.endswith(":"):
            cur_state = s[:-1].strip()
            blocks[cur_state] = []
        elif cur_state is not None and indent >= 4:
            blocks[cur_state].append(clean)
    return blocks

def audit_state_supermimic_config_yaml(config_path: Path) -> Dict[str, Any]:
    """Fail-closed auditor for 9cbbefdbbd `deploy/robots/h2x/config/config.yaml`."""
    errors: List[str] = []
    warnings: List[str] = []
    if not config_path.is_file():
        return {"passed": False, "errors": [f"Missing config.yaml: {config_path}"], "warnings": []}

    text = config_path.read_text(encoding="utf-8", errors="replace")

    # 1. Catch duplicate sibling YAML keys (e.g. duplicate FSM.SuperMimic_common at L120 & L146)
    dups = find_duplicate_yaml_keys(text)
    for d in dups:
        errors.append(
            f"Duplicate YAML key '{d['path']}' at lines {d['lines']} "
            f"(yaml-cpp silently overwrites earlier blocks — edits to the first block are ignored at runtime)"
        )

    # 2. Check virtual_remote_keys safety flag
    vm = re.search(r"^\s*virtual_remote_keys\s*:\s*(\S+)", text, flags=re.M)
    if vm and vm.group(1).lower() == "true":
        warnings.append("virtual_remote_keys is true (must be false on physical H2X hardware)")

    fsm_blocks = _extract_fsm_blocks(text)
    if "SuperMimic_common" not in fsm_blocks:
        errors.append("FSM.SuperMimic_common block missing in config.yaml")
        return {
            "passed": False,
            "config_path": str(config_path),
            "duplicate_keys": dups,
            "errors": errors,
            "warnings": warnings,
        }

    common_lines = fsm_blocks["SuperMimic_common"]
    common_text = "\n".join(common_lines)

    # 3. Validate ref_deviation safety parameters
    ref_m = re.search(r"ref_deviation\s*:\s*\{([^}]*)\}", common_text)
    ref_info: Dict[str, Any] = {}
    if not ref_m:
        errors.append("FSM.SuperMimic_common missing ref_deviation safety block")
    else:
        body = ref_m.group(1)
        en_m = re.search(r"enable\s*:\s*(true|false)", body, flags=re.I)
        gz_m = re.search(r"grav_z\s*:\s*([-+]?\d+(?:\.\d+)?)", body)
        fr_m = re.search(r"frames\s*:\s*(-?\d+)", body)
        gr_m = re.search(r"grace_ticks\s*:\s*(-?\d+)", body)
        if en_m:
            ref_info["enable"] = en_m.group(1).lower() == "true"
            if not ref_info["enable"]:
                warnings.append("ref_deviation.enable is false (60-degree orientation safety trip disabled)")
        if gz_m:
            gz = float(gz_m.group(1))
            ref_info["grav_z"] = gz
            if not (-1.0 < gz < 0.0):
                errors.append(f"ref_deviation.grav_z must be in (-1.0, 0.0), got {gz}")
        else:
            errors.append("ref_deviation missing grav_z")
        if fr_m:
            fr = int(fr_m.group(1))
            ref_info["frames"] = fr
            if fr < 1:
                errors.append(f"ref_deviation.frames must be >= 1, got {fr}")
        if gr_m:
            gr = int(gr_m.group(1))
            ref_info["grace_ticks"] = gr
            if gr < 0:
                errors.append(f"ref_deviation.grace_ticks must be >= 0, got {gr}")

    # 4. Validate direct_reference_joints (State_SuperMimic.cpp:229-237: must be policy joints)
    drj_m = re.search(r"direct_reference_joints\s*:\s*\[([^\]]*)\]", common_text, flags=re.S)
    direct_ref_joints: List[str] = []
    if drj_m:
        direct_ref_joints = [s.strip().strip("'\"") for s in drj_m.group(1).split(",") if s.strip()]
        for jn in direct_ref_joints:
            if jn not in H2X_SDK_JOINT_SET:
                errors.append(f"direct_reference_joints contains unknown H2X SDK joint '{jn}'")
            elif jn not in H2X_POLICY_JOINT_NAMES:
                errors.append(
                    f"direct_reference_joints '{jn}' is a held wrist/head joint (not a policy joint; "
                    f"State_SuperMimic.cpp:237 throws runtime_error)"
                )

    # 5. Validate gain_override {joint: [kp, kd]} (State_SuperMimic.cpp:240-249)
    gain_overrides: Dict[str, List[float]] = {}
    in_go = False
    for ln in common_lines:
        ind = len(ln) - len(ln.lstrip())
        s = ln.lstrip()
        if ind == 4 and s.startswith("gain_override:"):
            in_go = True
            continue
        if in_go:
            if ind <= 4:
                in_go = False
                continue
            gm = re.match(r"^([A-Za-z0-9_]+)\s*:\s*\[([^\]]*)\]", s)
            if gm:
                jname = gm.group(1)
                vals = [float(x) for x in NUM_RE.findall(gm.group(2))]
                gain_overrides[jname] = vals
                if jname not in H2X_SDK_JOINT_SET:
                    errors.append(f"gain_override contains unknown H2X SDK joint '{jname}'")
                if len(vals) != 2 or any(not math.isfinite(v) or v <= 0.0 for v in vals):
                    errors.append(f"gain_override['{jname}'] must be [kp > 0, kd > 0], got {vals}")

    # 6. Validate registered type: SuperMimic states in FSM._
    sm_states: List[str] = []
    if "_" in fsm_blocks:
        cur_reg: Optional[str] = None
        for ln in fsm_blocks["_"]:
            ind = len(ln) - len(ln.lstrip())
            s = ln.lstrip()
            if ind == 4 and s.endswith(":"):
                cur_reg = s[:-1].strip()
            elif ind >= 6 and cur_reg and re.match(r"^type\s*:\s*SuperMimic\b", s):
                sm_states.append(cur_reg)
        for st_name in sm_states:
            if st_name not in fsm_blocks:
                errors.append(f"Registered SuperMimic state '{st_name}' missing its FSM block")
            else:
                st_txt = "\n".join(fsm_blocks[st_name])
                for req_k in ("policy:", "motion_file:", "start_frame:", "play_frames:"):
                    if req_k not in st_txt:
                        errors.append(f"SuperMimic state '{st_name}' missing required key '{req_k[:-1]}'")

    return {
        "passed": len(errors) == 0,
        "config_path": str(config_path),
        "duplicate_keys": dups,
        "ref_deviation": ref_info,
        "direct_reference_joints": direct_ref_joints,
        "gain_override_count": len(gain_overrides),
        "supermimic_states_count": len(sm_states),
        "errors": errors,
        "warnings": warnings,
    }

# ---------------- Pure-Stdlib .npz / .npy Reader ----------------

def _read_npy_header_and_data(raw: bytes) -> Tuple[str, Tuple[int, ...], bool, bytes]:
    if len(raw) < 10 or raw[:6] != b"\x93NUMPY":
        raise ValueError("Invalid NPY magic header")
    major, minor = raw[6], raw[7]
    if major == 1:
        hlen = struct.unpack("<H", raw[8:10])[0]
        off = 10
    elif major in (2, 3):
        hlen = struct.unpack("<I", raw[8:12])[0]
        off = 12
    else:
        raise ValueError(f"Unsupported NPY version {major}.{minor}")
    hdr = ast.literal_eval(raw[off:off + hlen].decode("latin1"))
    return str(hdr["descr"]), tuple(int(x) for x in hdr["shape"]), bool(hdr.get("fortran_order", False)), raw[off + hlen:]

def audit_motion_npz(npz_path: Path, expected_fps: float = 50.0) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []
    if not npz_path.is_file():
        return {"passed": False, "errors": [f"Missing motion .npz file: {npz_path}"], "warnings": []}

    raw_head = npz_path.read_bytes()[:64]
    if raw_head.startswith(b"version https://git-lfs.github.com/spec/v1"):
        return {
            "passed": False,
            "errors": [f"Motion .npz is an unresolved Git LFS pointer: {npz_path}"],
            "warnings": [],
        }

    meta: Dict[str, Dict[str, Any]] = {}
    fps_val: Optional[float] = None
    try:
        with zipfile.ZipFile(npz_path, "r") as zf:
            names = {n[:-4] if n.endswith(".npy") else n: n for n in zf.namelist()}
            required = {
                "root_pos_w": 3,
                "root_quat_w": 4,
                "joint_pos": EXPECTED_TOTAL_DOF,
                "joint_vel": EXPECTED_TOTAL_DOF,
            }
            frame_counts: Dict[str, int] = {}
            for key, exp_cols in required.items():
                if key not in names:
                    errors.append(f"Motion .npz missing required array '{key}'")
                    continue
                descr, shape, fortran_order, payload = _read_npy_header_and_data(zf.read(names[key]))
                meta[key] = {"descr": descr, "shape": list(shape), "fortran_order": fortran_order}
                if len(shape) != 2 or shape[1] != exp_cols:
                    errors.append(f"Array '{key}' shape must be [N, {exp_cols}], got {list(shape)}")
                else:
                    frame_counts[key] = shape[0]
                    if shape[0] < EXPECTED_GOAL_FRAMES:
                        errors.append(
                            f"Array '{key}' has only {shape[0]} frames (< kGoalFrames={EXPECTED_GOAL_FRAMES})"
                        )
                if descr not in ("<f4", "=f4", "f4"):
                    errors.append(
                        f"Array '{key}' dtype is '{descr}', but State_Track.cpp:48-51 calls .as<float>() "
                        f"which requires float32 ('<f4')"
                    )
                elif key == "root_quat_w" and len(shape) == 2 and shape[1] == 4 and shape[0] > 0:
                    # Sample first, middle, and last frame quaternions for NaN/Inf/unit-norm
                    # Supports both C-order and Fortran-order (column-major, as in upstream synthetic_biped_gait_demo.npz
                    # and handled by deploy/robots/h2x/include/NpzReader.h:141-160).
                    n_frames = shape[0]
                    sample_indices = sorted({0, n_frames // 2, n_frames - 1})
                    for si in sample_indices:
                        if fortran_order:
                            vals = []
                            for col in range(4):
                                off_b = (col * n_frames + si) * 4
                                if off_b + 4 <= len(payload):
                                    vals.append(struct.unpack("<f", payload[off_b:off_b + 4])[0])
                            if len(vals) != 4:
                                continue
                            w, x, y, z = vals
                        else:
                            byte_off = si * 16
                            if byte_off + 16 > len(payload):
                                continue
                            w, x, y, z = struct.unpack("<4f", payload[byte_off:byte_off + 16])
                        if not all(math.isfinite(v) for v in (w, x, y, z)):
                            errors.append(f"root_quat_w[{si}] contains NaN/Inf")
                            break
                        norm = math.sqrt(w * w + x * x + y * y + z * z)
                        if abs(norm - 1.0) > 1e-2:
                            errors.append(
                                f"root_quat_w[{si}] is not unit-normalized (norm={norm:.4f})"
                            )
                            break

            if len(set(frame_counts.values())) > 1:
                errors.append(f"Mismatched frame counts across motion arrays: {frame_counts}")

            if "fps" in names:
                fdescr, fshape, _ffort, fpayload = _read_npy_header_and_data(zf.read(names["fps"]))
                if fdescr in ("<f4", "=f4") and len(fpayload) >= 4:
                    fps_val = float(struct.unpack("<f", fpayload[:4])[0])
                elif fdescr in ("<f8", "=f8") and len(fpayload) >= 8:
                    fps_val = float(struct.unpack("<d", fpayload[:8])[0])
                elif fdescr in ("<i4", "=i4") and len(fpayload) >= 4:
                    fps_val = float(struct.unpack("<i", fpayload[:4])[0])
                elif fdescr in ("<i8", "=i8") and len(fpayload) >= 8:
                    fps_val = float(struct.unpack("<q", fpayload[:8])[0])
                if fps_val is None or abs(fps_val - expected_fps) > 0.5:
                    errors.append(f"Motion .npz fps={fps_val} does not match expected {expected_fps} Hz")
            else:
                warnings.append("Motion .npz omits 'fps' scalar (State_Track.cpp defaults dt to 0.02 / 50 Hz)")
    except zipfile.BadZipFile:
        errors.append(f"Corrupt or non-ZIP .npz file: {npz_path}")
    except Exception as exc:
        errors.append(f"Failed to read motion .npz: {exc}")

    return {
        "passed": len(errors) == 0,
        "npz_path": str(npz_path),
        "fps": fps_val,
        "arrays": meta,
        "errors": errors,
        "warnings": warnings,
    }

def audit_supermimic_h2x(
    *,
    policy_dir: Optional[Path] = None,
    deploy_yaml: Optional[Path] = None,
    config_yaml: Optional[Path] = None,
    onnx_path: Optional[Path] = None,
    npz_path: Optional[Path] = None,
    yaml_only: bool = False,
    require_onnx_metadata: bool = False,
) -> Dict[str, Any]:
    if policy_dir is not None:
        deploy_yaml = deploy_yaml or (policy_dir / "params" / "deploy.yaml")
        if not yaml_only:
            onnx_path = onnx_path or (policy_dir / "exported" / "policy.onnx")
            if npz_path is None:
                cand = sorted((policy_dir / "params").glob("*.npz"))
                npz_path = cand[0] if cand else (policy_dir / "params" / "synthetic_biped_gait_demo.npz")

    if deploy_yaml is None and config_yaml is None and onnx_path is None and npz_path is None:
        return {"passed": False, "errors": ["Must provide --config-yaml (9cbbefdbbd), --policy-dir, or --deploy-yaml (e37cf27829)"]}

    cfg_res = audit_state_supermimic_config_yaml(config_yaml) if config_yaml is not None else None
    yaml_res = audit_deploy_yaml(deploy_yaml) if deploy_yaml is not None else None
    req_meta = require_onnx_metadata or (config_yaml is not None)
    onnx_res = (
        inspect_onnx_contract(onnx_path, require_state_supermimic_metadata=req_meta)
        if (onnx_path is not None and not yaml_only)
        else None
    )
    expected_fps = (1.0 / yaml_res["step_dt"]) if (yaml_res and yaml_res.get("step_dt")) else 50.0
    npz_res = audit_motion_npz(npz_path, expected_fps=expected_fps) if (npz_path is not None and not yaml_only) else None

    all_errors: List[str] = []
    if cfg_res is not None:
        all_errors.extend(cfg_res["errors"])
    if yaml_res is not None:
        all_errors.extend(yaml_res["errors"])
    if onnx_res is not None:
        all_errors.extend(onnx_res["errors"])
    if npz_res is not None:
        all_errors.extend(npz_res["errors"])

    mode = "state_supermimic_9cbbefdbbd" if config_yaml is not None else "legacy_state_track_e37cf27829"
    return {
        "passed": len(all_errors) == 0,
        "schema": "unitree_supermimic_h2x_audit/1.2.1",
        "mode": mode,
        "target": "unitree_rl_mjlab@supermimic (H2X 31-DOF / 23 CTRL + 8 HELD)",
        "yaml_only": yaml_only,
        "config_yaml": cfg_res,
        "deploy_yaml": yaml_res,
        "onnx": onnx_res,
        "motion_npz": npz_res,
        "errors": all_errors,
    }

def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only offline preflight auditor for Unitree H2X SuperMimic (9cbbefdbbd State_SuperMimic & legacy e37cf27829)."
    )
    parser.add_argument("--config-yaml", type=Path, default=None, help="Path to 9cbbefdbbd deploy/robots/h2x/config/config.yaml")
    parser.add_argument("--policy-dir", type=Path, default=None, help="Path to legacy e37cf27829 deploy/robots/h2x/config/policy/mimic/<clip>")
    parser.add_argument("--deploy-yaml", type=Path, default=None, help="Explicit path to legacy params/deploy.yaml")
    parser.add_argument("--onnx", type=Path, default=None, help="Explicit path to exported policy_motion.onnx / policy.onnx")
    parser.add_argument("--npz", type=Path, default=None, help="Explicit path to reference motion .npz")
    parser.add_argument("--yaml-only", action="store_true", help="Audit YAML contract only (skip ONNX & .npz)")
    parser.add_argument("--require-onnx-metadata", action="store_true", help="Require State_SuperMimic ONNX custom metadata_props")
    args = parser.parse_args(argv)

    report = audit_supermimic_h2x(
        policy_dir=args.policy_dir,
        deploy_yaml=args.deploy_yaml,
        config_yaml=args.config_yaml,
        onnx_path=args.onnx,
        npz_path=args.npz,
        yaml_only=args.yaml_only,
        require_onnx_metadata=args.require_onnx_metadata,
    )
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1

if __name__ == "__main__":
    sys.exit(main())
