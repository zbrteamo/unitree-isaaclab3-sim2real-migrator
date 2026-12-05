#!/usr/bin/env python3
"""Read-only, fail-closed offline deployment auditor for Unitree H2X SuperMimic.

Audits the C++ deployment contract introduced on
`unitreerobotics/unitree_rl_mjlab@supermimic` (commit `e37cf27829`,
`deploy/robots/h2x/`):
  1. 31-DOF `joint_ids_map` permutation & motor slots (head 15-16 -> slots 29-30;
     arms 17-30 -> slots 15-28), positive 31-element stiffness/damping, `step_dt=0.02`.
  2. Disjoint 23 CTRL + 8 HELD = 31 joint partition
     (`held_joint_ids: [15, 16, 21, 22, 23, 28, 29, 30]`), 23-element action
     `scale` and `offset`.
  3. Observation & ONNX I/O contract: input `obs` (1590 = 910 history + 680 goal
     window), input `time_step` (1), output `actions` (23), plus `.onnx.data`
     external-weight pairing check (pure-stdlib protobuf wire parser).
  4. Reference motion `.npz` contract (`State_Track.cpp:16-51`): required arrays
     `root_pos_w [N,3]`, `root_quat_w [N,4]`, `joint_pos [N,31]`,
     `joint_vel [N,31]` in float32 (`<f4`), `N >= 10`, unit-norm quaternions,
     and `fps == 50` matching `step_dt == 0.02`.

Zero external dependencies (Python 3.9+ stdlib only). Returns exit code 0 only
when all requested checks pass; fails closed (exit code 1) otherwise.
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


def inspect_onnx_contract(onnx_path: Path) -> Dict[str, Any]:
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

    try:
        graph_buf: Optional[bytes] = None
        for fnum, wtype, val in _iter_proto_fields(raw):
            if fnum == 7 and wtype == 2:
                graph_buf = val
                break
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
        "external_data_refs": sorted(external_files),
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
                    # Supports both C-order and Fortran-order (column-major, as in upstream walk1_subject2.npz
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
    onnx_path: Optional[Path] = None,
    npz_path: Optional[Path] = None,
    yaml_only: bool = False,
) -> Dict[str, Any]:
    if policy_dir is not None:
        deploy_yaml = deploy_yaml or (policy_dir / "params" / "deploy.yaml")
        if not yaml_only:
            onnx_path = onnx_path or (policy_dir / "exported" / "policy.onnx")
            if npz_path is None:
                cand = sorted((policy_dir / "params").glob("*.npz"))
                npz_path = cand[0] if cand else (policy_dir / "params" / "walk1_subject2.npz")

    if deploy_yaml is None:
        return {"passed": False, "errors": ["Must provide --policy-dir or --deploy-yaml"]}

    yaml_res = audit_deploy_yaml(deploy_yaml)
    onnx_res = inspect_onnx_contract(onnx_path) if (onnx_path is not None and not yaml_only) else None
    expected_fps = (1.0 / yaml_res["step_dt"]) if yaml_res.get("step_dt") else 50.0
    npz_res = audit_motion_npz(npz_path, expected_fps=expected_fps) if (npz_path is not None and not yaml_only) else None

    all_errors: List[str] = list(yaml_res["errors"])
    if onnx_res is not None:
        all_errors.extend(onnx_res["errors"])
    if npz_res is not None:
        all_errors.extend(npz_res["errors"])

    return {
        "passed": len(all_errors) == 0,
        "target": "unitree_rl_mjlab@supermimic (H2X 31-DOF / 23 CTRL + 8 HELD)",
        "yaml_only": yaml_only,
        "deploy_yaml": yaml_res,
        "onnx": onnx_res,
        "motion_npz": npz_res,
        "errors": all_errors,
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only offline preflight auditor for Unitree H2X SuperMimic deploy contracts."
    )
    parser.add_argument("--policy-dir", type=Path, default=None, help="Path to deploy/robots/h2x/config/policy/mimic/<clip>")
    parser.add_argument("--deploy-yaml", type=Path, default=None, help="Explicit path to params/deploy.yaml")
    parser.add_argument("--onnx", type=Path, default=None, help="Explicit path to exported/policy.onnx")
    parser.add_argument("--npz", type=Path, default=None, help="Explicit path to reference motion .npz")
    parser.add_argument("--yaml-only", action="store_true", help="Audit deploy.yaml contract only (skip ONNX & .npz)")
    args = parser.parse_args(argv)

    report = audit_supermimic_h2x(
        policy_dir=args.policy_dir,
        deploy_yaml=args.deploy_yaml,
        onnx_path=args.onnx,
        npz_path=args.npz,
        yaml_only=args.yaml_only,
    )
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
