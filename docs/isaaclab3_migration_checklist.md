# Unitree Isaac Lab 3.0 / Isaac Sim 6.1 Migration Checklist (G1, R1, H2 & As2)

> **Fail-Closed Bench Policy**: Every physical hardware verification row below begins in `PENDING` state. Never mark `PASS` or energize actuators on a physical robot until your local `unitree_rl_lab` clone passes offline pre-flight checks, MuJoCo DDS dry-run succeeds, and physical gantry/E-stop hardware is engaged.

## 1. Upstream Breaking Changes Covered (`unitreerobotics/unitree_rl_lab`)

| Upstream Reference | Affected Scope | Failure Mode If Skipped | Local Pre-Flight Mitigation |
| --- | --- | --- | --- |
| [PR #156](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | G1, Go2, R1, H2, As2 tasks & deploy configs | New Isaac Lab 3.0 task entrypoints (`resolve_task_config`, `isaaclab_physx.PhysxCfg`, external robot assets) break old 2.x launch scripts | Pin commit SHA, confirm external robot asset URDF/USD SHA-256 parity |
| [PR #153](https://github.com/unitreerobotics/unitree_rl_lab/pull/153) | Mimic & motion-tracking `.npz` datasets | Quaternions switched to `xyzw`; `MotionLoader` rejects legacy `.npz` archives missing `quat_order` or using `wxyz` | Run `scripts/audit_npz_quat_order.py --npz <file.npz> --expected-order xyzw` |
| [PR #155](https://github.com/unitreerobotics/unitree_rl_lab/pull/155) | `b2`, `go2`, `go2w`, `h1`, `h1_2` C++ deploy controllers | Fresh clones ignore `*.so` via `.gitignore`; CMake fails with `No rule to make target .../libonnxruntime.so` | Run `scripts/preflight_onnxruntime_and_eigen.py --repo-root <clone>` |
| [PR #152](https://github.com/unitreerobotics/unitree_rl_lab/pull/152) | Mimic orientation observation (`motion_anchor_ori_b`) | `auto rot = ...toRotationMatrix().transpose();` leaves a dangling Eigen expression referencing a destroyed temporary (UB) | Run `scripts/preflight_onnxruntime_and_eigen.py --repo-root <clone>` and materialize as `Eigen::Matrix3f` |

## 2. Per-Model Hardware Migration & Physical Acceptance Matrix (`PENDING`)

| Target Robot Model | Isaac Lab 3.0 Task Family (`PR #156`) | Transport & SDK Requirement | Required Pre-Flight Checks | Physical Bench Status |
| --- | --- | --- | --- | --- |
| **Unitree G1 EDU (23 / 29-DOF)** | Velocity, Direct Warp, Mimic (`xyzw` `.npz`) | Wired `unitree_sdk2` (CycloneDDS `0.10.2`), EDU low-level unlock | `audit_npz_quat_order.py` + `preflight_onnxruntime_and_eigen.py` + `unitree_mujoco` DDS dry-run + overhead gantry | `PENDING` |
| **Unitree R1 (Humanoid) vs. R1-7a (Arm)** | R1 Manager / Flat Manager / Flat Direct velocity (`PR #156`) | Confirm exact humanoid R1 `unitree_sdk2` vs. standalone `r1-7a_sdk` (Ubuntu 20.04+ C++ serial, NOT `unitree_sdk2`) | Verify URDF joint map + ankle `rt/lowcmd` mapping before energizing motors | `PENDING` |
| **Unitree H2 / H2-X (Full-Size Humanoid)** | H2 Manager / Flat Manager / Flat Direct velocity (`PR #156`) | Wired `unitree_sdk2` (CycloneDDS `0.10.2`); cross-check against `unitree_rl_mjlab` | Mandatory heavy-load gantry, hardware E-stop, torque/velocity clamps; research & static display scope only (no commercial choreography) | `PENDING` |
| **Unitree As2 EDU (Industrial Quadruped)** | As2 Manager / Flat Manager / Flat Direct velocity (`PR #156`) | Wired `unitree_sdk2` / `unitree_ros2` with EDU low-level permission | Confirm `libonnxruntime.so` versioned link (`PR #155`), read-only state Hz check, clear floor perimeter | `PENDING` |

## 3. Pre-Physical-Replay Sign-Off Checklist

- [ ] (`PENDING`) `python scripts/audit_npz_quat_order.py --npz <motion.npz> --expected-order xyzw` exited `0` (zero `wxyz` / NaN / unit-norm defects).
- [ ] (`PENDING`) `python scripts/preflight_onnxruntime_and_eigen.py --repo-root <unitree_rl_lab_clone>` exited `0` (zero unversioned `libonnxruntime.so` broken CMake targets and zero `auto ...toRotationMatrix().transpose()` Eigen UB hits).
- [ ] (`PENDING`) Exported `policy.onnx` action dimension matches exact physical DOF (e.g., 23 vs. 29 DOF on G1 EDU) and `deploy.yaml` `joint_ids_map` / `stiffness` / `damping`.
- [ ] (`PENDING`) `unitree_mujoco` DDS simulation dry-run completed with stable standing/walking and verified E-stop damping fallback.
- [ ] (`PENDING`) Hardware E-stop tested, load-rated gantry engaged (humanoids), and local network isolated from lab Wi-Fi.

## 4. Honest Scope & Engineering Support

- Offline unit tests in this repository verify parser and scanner logic on synthetic fixtures (`100% PASS`); they do **not** substitute for real-robot bench testing on your delivered hardware.
- Unitree Go2 / Go2-W factory WebRTC stacks are strictly excluded from remote SSH fleet automation (**GUMA Robots Studio** targets standardized Unitree G1 EDU fleets).
- **Get an itemized Unitree G1 EDU quote + 1-on-1 engineering onboarding**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=release_v1&utm_campaign=unitree_isaaclab3_sim2real_migrator&utm_content=v1_0_0>
- **WhatsApp Business**: [+86 199 0379 9558](https://wa.me/8619903799558)
