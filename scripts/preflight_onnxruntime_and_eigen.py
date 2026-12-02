#!/usr/bin/env python3
"""Read-only, fail-closed pre-flight scanner for cloned unitree_rl_lab workspaces.

Catches two breaking upstream C++ deploy issues before compilation:
  1. Missing unversioned `libonnxruntime.so` targets (unitree_rl_lab PR #155):
     Fresh clones exclude `*.so` via `.gitignore` and ship versioned
     `libonnxruntime.so.1.22.0` / `libonnxruntime.so.1`, causing CMake builds for
     b2/go2/go2w/h1/h1_2 to fail with "No rule to make target .../libonnxruntime.so".
  2. Dangling Eigen `.toRotationMatrix().transpose()` stored via `auto`
     (unitree_rl_lab PR #152): undefined behavior in Mimic orientation observation
     when the temporary matrix is destroyed at the semicolon.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import sys
from pathlib import Path
from typing import Any, Dict, List

UNVERSIONED_ORT_RE = re.compile(r"libonnxruntime\.so(?![.\d])")
DANGLING_EIGEN_RE = re.compile(
    r"\bauto\s+\w+\s*=\s*[^;\n]*\.toRotationMatrix\s*\(\s*\)\s*\.transpose\s*\(\s*\)"
)
SKIP_DIRS = {".git", "build", "__pycache__", ".venv", "venv", "node_modules"}


def scan_unitree_rl_lab_clone(
    repo_root: Path,
    check_toolchain: bool = False,
) -> Dict[str, Any]:
    errors: List[str] = []
    warnings: List[str] = []
    onnx_findings: List[Dict[str, Any]] = []
    eigen_findings: List[Dict[str, Any]] = []

    if not repo_root.exists() or not repo_root.is_dir():
        return {
            "repo_root": str(repo_root),
            "passed": False,
            "errors": [f"Target directory does not exist or is not a directory: {repo_root}"],
            "warnings": [],
            "onnxruntime_inventory": {},
            "onnxruntime_cmake_issues": [],
            "eigen_ub_issues": [],
        }

    unversioned_so_files: List[str] = []
    versioned_so_files: List[str] = []
    cmake_files: List[Path] = []
    cpp_files: List[Path] = []

    for dirpath, dirnames, filenames in os.walk(repo_root):
        dirnames[:] = [d for d in sorted(dirnames) if d not in SKIP_DIRS]
        for fn in sorted(filenames):
            full = Path(dirpath) / fn
            rel = str(full.relative_to(repo_root)).replace("\\", "/")
            if fn == "libonnxruntime.so":
                unversioned_so_files.append(rel)
            elif fn.startswith("libonnxruntime.so."):
                versioned_so_files.append(rel)
            elif fn == "CMakeLists.txt" or fn.endswith(".cmake"):
                cmake_files.append(full)
            elif full.suffix.lower() in {".h", ".hpp", ".hh", ".c", ".cc", ".cpp", ".cxx"}:
                cpp_files.append(full)

    if not cmake_files and not cpp_files:
        errors.append(
            "No CMakeLists.txt or C/C++ files found in target directory (fail-closed against wrong/empty path)"
        )

    # 1. Check CMake references to unversioned libonnxruntime.so when unversioned lib is absent
    for cm in cmake_files:
        rel = str(cm.relative_to(repo_root)).replace("\\", "/")
        text = cm.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            stripped = line.strip()
            if stripped.startswith("#"):
                continue
            if UNVERSIONED_ORT_RE.search(line):
                if not unversioned_so_files:
                    finding = {
                        "file": rel,
                        "line": lineno,
                        "snippet": stripped[:180],
                        "versioned_candidates": versioned_so_files,
                        "remediation": (
                            "Link the versioned library (e.g., libonnxruntime.so.1.22.0 per unitree_rl_lab PR #155) "
                            "or create a local symlink libonnxruntime.so -> libonnxruntime.so.1.22.0."
                        ),
                    }
                    onnx_findings.append(finding)
                    errors.append(
                        f"Missing unversioned libonnxruntime.so referenced by {rel}:{lineno} "
                        f"(versioned libs present: {len(versioned_so_files)}; see unitree_rl_lab PR #155)"
                    )

    if not unversioned_so_files and not versioned_so_files:
        warnings.append(
            "No libonnxruntime.so* binary found inside clone; ensure ONNX Runtime 1.22.0+ is installed in system or third_party lib paths."
        )

    # 2. Check C++ sources for dangling Eigen transpose expression bound with `auto` (PR #152)
    for cf in cpp_files:
        rel = str(cf.relative_to(repo_root)).replace("\\", "/")
        text = cf.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            stripped = line.strip()
            if stripped.startswith("//"):
                continue
            if DANGLING_EIGEN_RE.search(line):
                finding = {
                    "file": rel,
                    "line": lineno,
                    "snippet": stripped[:180],
                    "remediation": (
                        "Materialize as explicit `Eigen::Matrix3f` instead of `auto` so the transpose expression "
                        "does not dangle on a destroyed temporary (unitree_rl_lab PR #152)."
                    ),
                }
                eigen_findings.append(finding)
                errors.append(
                    f"Dangling Eigen transpose expression via `auto` in {rel}:{lineno} (UB; see unitree_rl_lab PR #152)"
                )

    toolchain_status: Dict[str, Any] = {}
    if check_toolchain:
        for tool in ("cmake", "g++", "ninja"):
            found = shutil.which(tool)
            toolchain_status[tool] = found or "MISSING"
            if tool in ("cmake", "g++") and not found:
                errors.append(f"Required C++ build tool '{tool}' not found in PATH")

    return {
        "repo_root": str(repo_root),
        "cmake_files_scanned": len(cmake_files),
        "cpp_files_scanned": len(cpp_files),
        "onnxruntime_inventory": {
            "unversioned_libonnxruntime_so": unversioned_so_files,
            "versioned_libonnxruntime_so": versioned_so_files,
        },
        "onnxruntime_cmake_issues": onnx_findings,
        "eigen_ub_issues": eigen_findings,
        "toolchain": toolchain_status if check_toolchain else "not_checked",
        "passed": len(errors) == 0,
        "errors": errors,
        "warnings": warnings,
    }


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Fail-closed pre-flight checker for unitree_rl_lab ONNX Runtime (PR #155) & Eigen UB (PR #152)."
    )
    parser.add_argument(
        "--repo-root",
        required=True,
        help="Path to local unitree_rl_lab clone (or deploy subdirectory)",
    )
    parser.add_argument(
        "--check-toolchain",
        action="store_true",
        help="Also verify cmake and g++ exist in PATH",
    )
    args = parser.parse_args(argv)

    result = scan_unitree_rl_lab_clone(
        Path(args.repo_root),
        check_toolchain=args.check_toolchain,
    )
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
