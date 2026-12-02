#!/usr/bin/env python3
"""Read-only, fail-closed .npz quaternion order auditor for Unitree Isaac Lab 3.0 migration.

Checks motion/policy .npz archives for the Isaac Lab 3.0 / Isaac Sim 6.1 quaternion
convention change (unitreerobotics/unitree_rl_lab PR #153 & PR #156):
  1. Verifies the archive is a valid zip/.npz containing at least one .npy array.
  2. Fails closed if `quat_order` metadata is missing (legacy pre-3.0 .npz rejected by MotionLoader).
  3. Fails closed if `quat_order` does not match `--expected-order` (default: `xyzw`).
  4. Parses quaternion arrays (pure Python stdlib .npy parser — zero external dependencies)
     and fails closed on NaN/Inf, non-unit norm, or strong scalar-column contradiction
     (e.g., upright reference quats claiming `xyzw` while column 0 carries |w| > 0.75).
"""

from __future__ import annotations

import argparse
import ast
import json
import math
import struct
import sys
import zipfile
from pathlib import Path
from typing import Any, Dict, List, Tuple

VALID_ORDERS = ("xyzw", "wxyz")
QUAT_ARRAY_HINTS = ("quat", "ori", "orientation")


def _parse_npy_bytes(raw: bytes) -> Tuple[str, Tuple[int, ...], List[Any]]:
    """Minimal pure-stdlib NumPy .npy v1/v2/v3 reader for scalar strings and numeric arrays."""
    if len(raw) < 10 or raw[:6] != b"\x93NUMPY":
        raise ValueError("Invalid .npy magic header")
    major, minor = raw[6], raw[7]
    if major == 1:
        header_len = struct.unpack("<H", raw[8:10])[0]
        offset = 10
    elif major in (2, 3):
        header_len = struct.unpack("<I", raw[8:12])[0]
        offset = 12
    else:
        raise ValueError(f"Unsupported .npy version {major}.{minor}")

    header_bytes = raw[offset : offset + header_len]
    header = ast.literal_eval(header_bytes.decode("latin1").strip())
    descr: str = header["descr"]
    shape: Tuple[int, ...] = tuple(header["shape"])
    data = raw[offset + header_len :]

    count = 1
    for dim in shape:
        count *= dim

    # String / bytes scalar or 1D array
    if descr.startswith("<U") or descr.startswith("|U"):
        char_len = int(descr[2:])
        stride = char_len * 4
        vals = []
        for i in range(max(count, 1) if shape == () else count):
            chunk = data[i * stride : (i + 1) * stride]
            vals.append(chunk.decode("utf-32le").rstrip("\x00"))
        return descr, shape, vals
    if descr.startswith("|S") or descr.startswith("<S"):
        byte_len = int(descr[2:])
        vals = []
        for i in range(max(count, 1) if shape == () else count):
            chunk = data[i * byte_len : (i + 1) * byte_len]
            vals.append(chunk.decode("utf-8", errors="replace").rstrip("\x00"))
        return descr, shape, vals

    # Floating-point arrays (f4 / f8)
    endian = "<" if descr[0] in ("<", "|", "=") else ">"
    kind = descr[1:]
    fmt_map = {"f4": "f", "f8": "d", "i4": "i", "i8": "q"}
    if kind in fmt_map:
        elem_size = struct.calcsize(endian + fmt_map[kind])
        expected_bytes = count * elem_size
        if len(data) < expected_bytes:
            raise ValueError(f"Truncated .npy payload: expected {expected_bytes} B, got {len(data)} B")
        vals = list(struct.unpack(f"{endian}{count}{fmt_map[kind]}", data[:expected_bytes]))
        return descr, shape, vals

    return descr, shape, []


def _extract_quat_order(entries: Dict[str, Tuple[str, Tuple[int, ...], List[Any]]]) -> str | None:
    for key in ("quat_order", "quaternion_order"):
        if key in entries:
            _, _, vals = entries[key]
            if vals:
                return str(vals[0]).strip().lower()
    return None


def audit_npz(
    npz_path: Path,
    expected_order: str = "xyzw",
    norm_tol: float = 0.03,
    check_upright_heuristic: bool = True,
) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []
    arrays_summary: Dict[str, Any] = {}

    if expected_order not in VALID_ORDERS:
        raise ValueError(f"expected_order must be one of {VALID_ORDERS}")

    if not npz_path.exists() or not npz_path.is_file():
        return {
            "file": str(npz_path),
            "expected_order": expected_order,
            "passed": False,
            "errors": [f"File not found: {npz_path}"],
            "warnings": [],
            "arrays": {},
        }

    entries: Dict[str, Tuple[str, Tuple[int, ...], List[Any]]] = {}
    try:
        with zipfile.ZipFile(npz_path, "r") as zf:
            npy_names = [n for n in zf.namelist() if n.endswith(".npy")]
            if not npy_names:
                errors.append("Archive contains zero .npy entries (not a valid NumPy .npz motion archive)")
            for name in sorted(npy_names):
                key = name[:-4]
                descr, shape, vals = _parse_npy_bytes(zf.read(name))
                entries[key] = (descr, shape, vals)
                arrays_summary[key] = {"dtype": descr, "shape": list(shape)}
    except Exception as exc:
        return {
            "file": str(npz_path),
            "expected_order": expected_order,
            "passed": False,
            "errors": [f"Failed to read .npz archive: {exc}"],
            "warnings": [],
            "arrays": {},
        }

    detected_order = _extract_quat_order(entries)
    if detected_order is None:
        errors.append(
            "Missing required `quat_order` metadata key (Isaac Lab 3.0 MotionLoader rejects legacy pre-3.0 .npz archives; see unitree_rl_lab PR #153/#156)"
        )
    elif detected_order not in VALID_ORDERS:
        errors.append(f"Unrecognized quat_order='{detected_order}' (expected one of {VALID_ORDERS})")
    elif detected_order != expected_order:
        errors.append(
            f"Quaternion order mismatch: archive declares quat_order='{detected_order}', expected '{expected_order}'"
        )

    quat_arrays_checked = 0
    for key, (descr, shape, vals) in entries.items():
        if not shape or shape[-1] != 4:
            continue
        if not any(h in key.lower() for h in QUAT_ARRAY_HINTS):
            continue
        if descr[1:] not in ("f4", "f8"):
            warnings.append(f"Skipping non-float quaternion candidate '{key}' (dtype={descr})")
            continue

        quat_arrays_checked += 1
        n_quats = len(vals) // 4
        if n_quats == 0:
            errors.append(f"Quaternion array '{key}' is empty (shape={list(shape)})")
            continue

        max_norm_err = 0.0
        bad_nonfinite = 0
        sum_abs_c0 = 0.0
        sum_abs_c3 = 0.0

        for idx in range(n_quats):
            q0, q1, q2, q3 = vals[4 * idx : 4 * idx + 4]
            if not (math.isfinite(q0) and math.isfinite(q1) and math.isfinite(q2) and math.isfinite(q3)):
                bad_nonfinite += 1
                continue
            norm = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3)
            err = abs(norm - 1.0)
            if err > max_norm_err:
                max_norm_err = err
            sum_abs_c0 += abs(q0)
            sum_abs_c3 += abs(q3)

        mean_c0 = sum_abs_c0 / max(1, n_quats - bad_nonfinite)
        mean_c3 = sum_abs_c3 / max(1, n_quats - bad_nonfinite)
        arrays_summary[key].update(
            {
                "quat_count": n_quats,
                "nonfinite_count": bad_nonfinite,
                "max_norm_error": round(max_norm_err, 6),
                "mean_abs_col0": round(mean_c0, 4),
                "mean_abs_col3": round(mean_c3, 4),
            }
        )

        if bad_nonfinite > 0:
            errors.append(f"Quaternion array '{key}' contains {bad_nonfinite} non-finite (NaN/Inf) entries")
        if max_norm_err > norm_tol:
            errors.append(
                f"Quaternion array '{key}' violates unit-norm tolerance: max |norm-1|={max_norm_err:.4f} > {norm_tol}"
            )

        if check_upright_heuristic and bad_nonfinite == 0:
            if expected_order == "xyzw" and mean_c0 > 0.75 and mean_c3 < 0.35:
                errors.append(
                    f"Quaternion array '{key}' looks like wxyz data despite expecting xyzw "
                    f"(mean|col0|={mean_c0:.3f}, mean|col3|={mean_c3:.3f}); re-export via Isaac Lab 3.0 csv_to_npz"
                )
            elif expected_order == "wxyz" and mean_c3 > 0.75 and mean_c0 < 0.35:
                errors.append(
                    f"Quaternion array '{key}' looks like xyzw data despite expecting wxyz "
                    f"(mean|col0|={mean_c0:.3f}, mean|col3|={mean_c3:.3f})"
                )

    if quat_arrays_checked == 0:
        errors.append(
            "No float (*, 4) quaternion arrays found (expected key containing 'quat'/'ori' with last dim 4)"
        )

    return {
        "file": str(npz_path),
        "expected_order": expected_order,
        "detected_quat_order": detected_order,
        "quat_arrays_checked": quat_arrays_checked,
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "arrays": arrays_summary,
    }


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Read-only, fail-closed .npz quaternion order auditor for Unitree Isaac Lab 3.0."
    )
    parser.add_argument("--npz", required=True, help="Path to motion/policy .npz archive")
    parser.add_argument(
        "--expected-order",
        choices=VALID_ORDERS,
        default="xyzw",
        help="Required quaternion component ordering (Isaac Lab 3.0 uses xyzw)",
    )
    parser.add_argument(
        "--norm-tol",
        type=float,
        default=0.03,
        help="Maximum allowed |norm(q) - 1.0| tolerance (default: 0.03)",
    )
    parser.add_argument(
        "--disable-upright-heuristic",
        action="store_true",
        help="Disable scalar-column dominance heuristic for highly rotated acrobatic motions",
    )
    args = parser.parse_args(argv)

    result = audit_npz(
        Path(args.npz),
        expected_order=args.expected_order,
        norm_tol=args.norm_tol,
        check_upright_heuristic=not args.disable_upright_heuristic,
    )
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
