#!/usr/bin/env python3
"""Read-only, fail-closed auditor for unitree_rl_lab `isaaclab3.0` branch (PR #156, merge 746ccdfbd3).

Verifies task registration, local C++ deploy trees, exported ONNX + `.onnx.data`
external-weight pairs, and per-robot `deploy.yaml` contracts across all 5 robots
supported on `unitreerobotics/unitree_rl_lab@isaaclab3.0`:
  - g1_29dof (29 mapped joints / 29 motor gain slots)
  - go2      (12 mapped joints / 12 motor gain slots)
  - r1       (24 mapped joints / 31 SDK motor gain slots)  [added in PR #156]
  - h2       (29 mapped joints / 31 SDK motor gain slots)  [added in PR #156]
  - as2      (12 mapped joints / 12 motor gain slots)      [added in PR #156]

Zero external dependencies (Python 3.9+ stdlib only). Returns exit code 0 only when
every requested robot passes all static checks; fails closed (exit code 1) otherwise.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

REQUIRED_DEPLOY_YAML_KEYS = (
    "joint_ids_map",
    "step_dt",
    "stiffness",
    "damping",
    "default_joint_pos",
    "commands",
    "actions",
    "observations",
)

# Verified directly against unitreerobotics/unitree_rl_lab@isaaclab3.0 (PR #156, 746ccdfbd3)
ROBOT_SPECS: Dict[str, Dict[str, Any]] = {
    "g1_29dof": {
        "task_init_rel": "source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/g1/29dof/__init__.py",
        "expected_tasks": [
            "Unitree-G1-29dof-Velocity",
            "Unitree-G1-29dof-Velocity-Flat",
            "Unitree-G1-29dof-Velocity-Flat-Direct",
            "Unitree-G1-29dof-Velocity-Flat-Direct-Warp",
        ],
        "deploy_dir_rel": "deploy/robots/g1_29dof",
        "joint_ids_len": 29,
        "motor_gain_len": 29,
        "default_pos_len": 29,
    },
    "go2": {
        "task_init_rel": "source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go2/__init__.py",
        "expected_tasks": [
            "Unitree-Go2-Velocity",
            "Unitree-Go2-Velocity-Flat",
            "Unitree-Go2-Velocity-Flat-Direct",
        ],
        "deploy_dir_rel": "deploy/robots/go2",
        "joint_ids_len": 12,
        "motor_gain_len": 12,
        "default_pos_len": 12,
    },
    "r1": {
        "task_init_rel": "source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/r1/__init__.py",
        "expected_tasks": [
            "Unitree-R1-Velocity",
            "Unitree-R1-Velocity-Flat",
            "Unitree-R1-Velocity-Flat-Direct",
        ],
        "deploy_dir_rel": "deploy/robots/r1",
        "joint_ids_len": 24,
        "motor_gain_len": 31,
        "default_pos_len": 24,
    },
    "h2": {
        "task_init_rel": "source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/h2/__init__.py",
        "expected_tasks": [
            "Unitree-H2-Velocity",
            "Unitree-H2-Velocity-Flat",
            "Unitree-H2-Velocity-Flat-Direct",
        ],
        "deploy_dir_rel": "deploy/robots/h2",
        "joint_ids_len": 29,
        "motor_gain_len": 31,
        "default_pos_len": 29,
    },
    "as2": {
        "task_init_rel": "source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/as2/__init__.py",
        "expected_tasks": [
            "Unitree-As2-Velocity",
            "Unitree-As2-Velocity-Flat",
            "Unitree-As2-Velocity-Flat-Direct",
        ],
        "deploy_dir_rel": "deploy/robots/as2",
        "joint_ids_len": 12,
        "motor_gain_len": 12,
        "default_pos_len": 12,
    },
}

TASK_ID_RE = re.compile(r'id\s*=\s*["\']([^"\']+)["\']')
NUM_RE = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")


def _parse_top_level_yaml_blocks(text: str) -> Dict[str, str]:
    """Extract top-level YAML keys and their raw value blocks without external deps."""
    blocks: Dict[str, List[str]] = {}
    current_key: Optional[str] = None
    for raw_line in text.splitlines():
        stripped = raw_line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if not raw_line[0].isspace() and ":" in raw_line:
            key, rest = raw_line.split(":", 1)
            current_key = key.strip()
            blocks[current_key] = [rest.strip()]
        elif current_key is not None:
            blocks[current_key].append(stripped)
    return {k: " ".join(v).strip() for k, v in blocks.items()}


def _parse_numeric_list(block_str: str) -> Optional[List[float]]:
    if "[" in block_str and "]" in block_str:
        inner = block_str[block_str.find("[") + 1 : block_str.rfind("]")]
        nums = NUM_RE.findall(inner)
        return [float(x) for x in nums]
    nums = NUM_RE.findall(block_str)
    return [float(x) for x in nums] if nums else None


def audit_deploy_yaml(yaml_path: Path, robot: str) -> Dict[str, Any]:
    spec = ROBOT_SPECS[robot]
    errors: List[str] = []
    if not yaml_path.is_file():
        return {"file": str(yaml_path), "passed": False, "errors": [f"Missing deploy.yaml: {yaml_path}"]}

    text = yaml_path.read_text(encoding="utf-8", errors="ignore")
    blocks = _parse_top_level_yaml_blocks(text)

    for key in REQUIRED_DEPLOY_YAML_KEYS:
        if key not in blocks:
            errors.append(f"[{robot}] deploy.yaml missing required top-level key '{key}'")

    # Validate step_dt
    step_dt_val: Optional[float] = None
    if "step_dt" in blocks:
        m = NUM_RE.search(blocks["step_dt"])
        if not m:
            errors.append(f"[{robot}] deploy.yaml invalid step_dt: {blocks['step_dt']!r}")
        else:
            step_dt_val = float(m.group(0))
            if not (0.001 <= step_dt_val <= 0.1):
                errors.append(f"[{robot}] deploy.yaml step_dt={step_dt_val} outside safe [0.001, 0.1] s range")

    lengths: Dict[str, int] = {}
    for field, expected_len in (
        ("joint_ids_map", spec["joint_ids_len"]),
        ("stiffness", spec["motor_gain_len"]),
        ("damping", spec["motor_gain_len"]),
        ("default_joint_pos", spec["default_pos_len"]),
    ):
        if field in blocks:
            vals = _parse_numeric_list(blocks[field])
            if vals is None:
                errors.append(f"[{robot}] deploy.yaml failed to parse numeric list for '{field}'")
            else:
                lengths[field] = len(vals)
                if len(vals) != expected_len:
                    errors.append(
                        f"[{robot}] deploy.yaml '{field}' length={len(vals)} != expected {expected_len} "
                        f"(isaaclab3.0 PR #156 contract)"
                    )

    return {
        "file": str(yaml_path),
        "step_dt": step_dt_val,
        "parsed_lengths": lengths,
        "passed": len(errors) == 0,
        "errors": errors,
    }


def audit_isaaclab3_workspace(
    repo_root: Path,
    robots: Sequence[str] = ("g1_29dof", "go2", "r1", "h2", "as2"),
    require_onnx_external_data: bool = True,
) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []
    robot_reports: Dict[str, Any] = {}

    if not repo_root.exists() or not repo_root.is_dir():
        return {
            "repo_root": str(repo_root),
            "passed": False,
            "errors": [f"Target directory does not exist or is not a directory: {repo_root}"],
            "warnings": [],
            "robots": {},
        }

    for robot in robots:
        if robot not in ROBOT_SPECS:
            errors.append(f"Unsupported robot target '{robot}'; expected one of {sorted(ROBOT_SPECS)}")
            continue
        spec = ROBOT_SPECS[robot]
        r_errors: List[str] = []

        # 1. Task registration check (confirms isaaclab3.0 branch tasks exist)
        task_init = repo_root / spec["task_init_rel"]
        found_tasks: List[str] = []
        if not task_init.is_file():
            r_errors.append(
                f"[{robot}] Missing task registry file {spec['task_init_rel']} "
                "(are you on `main` instead of `git checkout isaaclab3.0`?)"
            )
        else:
            found_tasks = TASK_ID_RE.findall(task_init.read_text(encoding="utf-8", errors="ignore"))
            for expected_id in spec["expected_tasks"]:
                if expected_id not in found_tasks:
                    r_errors.append(f"[{robot}] Missing Isaac Lab 3.0 task ID '{expected_id}' in {spec['task_init_rel']}")

        # 2. Deploy directory & exported ONNX + .onnx.data companion check
        deploy_dir = repo_root / spec["deploy_dir_rel"]
        cmake_path = deploy_dir / "CMakeLists.txt"
        cfg_yaml = deploy_dir / "config/config.yaml"
        deploy_yaml = deploy_dir / "config/policy/velocity/v0/params/deploy.yaml"
        onnx_path = deploy_dir / "config/policy/velocity/v0/exported/policy.onnx"
        onnx_data_path = deploy_dir / "config/policy/velocity/v0/exported/policy.onnx.data"

        for req_file, label in (
            (cmake_path, "CMakeLists.txt"),
            (cfg_yaml, "config/config.yaml"),
            (onnx_path, "exported/policy.onnx"),
        ):
            if not req_file.is_file() or req_file.stat().st_size == 0:
                r_errors.append(f"[{robot}] Missing or empty required deploy artifact: {req_file.relative_to(repo_root)}")

        if require_onnx_external_data:
            if not onnx_data_path.is_file() or onnx_data_path.stat().st_size == 0:
                r_errors.append(
                    f"[{robot}] Missing or empty sibling ONNX external weights file "
                    f"{onnx_data_path.relative_to(repo_root)} (Isaac Lab 3.0 exports split policy.onnx + policy.onnx.data; "
                    "copying only policy.onnx fails at ONNX Runtime load)"
                )

        # 3. deploy.yaml schema & per-robot dimension check
        dy_report = audit_deploy_yaml(deploy_yaml, robot)
        r_errors.extend(dy_report["errors"])

        robot_reports[robot] = {
            "tasks_found": found_tasks,
            "deploy_yaml": dy_report,
            "onnx_exists": onnx_path.is_file() and onnx_path.stat().st_size > 0,
            "onnx_data_exists": onnx_data_path.is_file() and onnx_data_path.stat().st_size > 0,
            "passed": len(r_errors) == 0,
            "errors": r_errors,
        }
        errors.extend(r_errors)

    return {
        "schema": "unitree_isaaclab3_branch_audit/1.1.0",
        "repo_root": str(repo_root),
        "robots_checked": list(robots),
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
        "robots": robot_reports,
    }


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Fail-closed auditor for unitree_rl_lab `isaaclab3.0` (PR #156: G1, Go2, R1, H2, As2) tasks, deploy.yaml, and ONNX + .onnx.data pairs."
    )
    parser.add_argument("--repo-root", required=True, help="Path to local unitree_rl_lab clone checked out on isaaclab3.0")
    parser.add_argument(
        "--robots",
        nargs="+",
        default=["g1_29dof", "go2", "r1", "h2", "as2"],
        choices=sorted(ROBOT_SPECS),
        help="Subset of robots to validate (default: all 5 isaaclab3.0 robots)",
    )
    parser.add_argument(
        "--allow-single-file-onnx",
        action="store_true",
        help="Do not fail if sibling policy.onnx.data is absent (for consolidated single-file ONNX exports)",
    )
    args = parser.parse_args(argv)
    result = audit_isaaclab3_workspace(
        Path(args.repo_root),
        robots=args.robots,
        require_onnx_external_data=not args.allow_single_file_onnx,
    )
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
