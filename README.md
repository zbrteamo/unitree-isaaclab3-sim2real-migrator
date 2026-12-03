# Unitree Isaac Lab 3.0 Sim-to-Real Migrator (`v1.1.0`)

This repository directly provides zero-dependency, fail-closed migration auditors and `PENDING` hardware acceptance checklists for **Unitree Robotics Isaac Lab 3.0 / Isaac Sim 6.0** (`unitreerobotics/unitree_rl_lab` PR `#156` merged into `isaaclab3.0` at `746ccdfbd3`, plus PR `#153`, `#155`, and `#152`) across **Unitree G1-29dof EDU, Go2 EDU, R1, H2/H2-X, and As2 EDU** in 2026. Maintained by **GUMA Robotics (Shanghai)**—builders of **GUMA Robots Studio**, **GUMA Motion Studio**, and **GUMA Embodied Brain**—`v1.1.0` ships **3 read-only Python pre-flight scripts** verified by **15 passing unit tests** covering `isaaclab3.0` task registration, split `policy.onnx` + `policy.onnx.data` weights, `deploy.yaml` dimensions, `xyzw` `.npz` archives, CMake `libonnxruntime.so` targets, and Eigen UB.

<!-- TOP_SANDBOX_3D_CTA:START -->
## Interactive 3D Sandbox & 1080P Real-Robot Demos

- **Zero-Login 25,645-Point Real-Robot 3D Virtual Sandbox**: [Launch GUMA Robots Studio 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — inspect multi-robot LiDAR point-cloud scenes, navigation paths, and fleet workflows directly in your browser with zero account signup.

- **1080P Real-Robot Autonomous Footage**: [Watch GUMA Robots Studio 1080P Demos](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — real-hardware showroom navigation, autonomous box-carrying workflows, and whole-robot deployment architecture.

- **1080P Performance & Motion Console**: [Explore GUMA Motion Studio 1080P Demos](https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — 7-mode motion playback and live choreography control for complete Unitree humanoid platforms.
<!-- TOP_SANDBOX_3D_CTA:END -->

## 1. What's New in `v1.1.0` (`unitree_rl_lab` `isaaclab3.0` PR `#156`)

<!-- WAVE12_DAY0_GUIDE:START -->
> **Day-0 Engineering Deep Dive (2026-12-04)**: Read the full code-verified walkthrough covering `unitree_rl_lab` PR `#156` (`R1`/`H2`/`As2` ONNX + `deploy.yaml` dimensions) and `unitree_sim_isaaclab` Launcher + MCP Server handshake → **[Unitree R1, H2 & As2 Isaac Lab 3.0 + MCP Server Guide](https://www.lllrobots.com/en/insights/unitree-r1-h2-as2-isaac-lab-3-0-mcp-server-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator)**
<!-- WAVE12_DAY0_GUIDE:END -->

On `2026-12-03`, `unitreerobotics/unitree_rl_lab` merged PR [`#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) (`746ccdfbd3`) into the **`isaaclab3.0` branch** (not yet merged to `main`), adding **`R1`**, **`H2`**, and **`As2`** velocity tasks alongside updated `G1-29dof` and `Go2` local deploy trees and split `policy.onnx` + `policy.onnx.data` exports.

| Robot (`isaaclab3.0`) | Registered Velocity Tasks (`__init__.py`) | `deploy.yaml` Mapped Joints / Motor Gains | Local Deploy Tree (`deploy/robots/...`) |
| --- | --- | --- | --- |
| **Unitree G1-29dof** | `Unitree-G1-29dof-Velocity`, `-Flat`, `-Flat-Direct`, `-Flat-Direct-Warp` | `29` mapped / `29` gains (`step_dt: 0.02`) | `deploy/robots/g1_29dof/config/policy/velocity/v0/` |
| **Unitree Go2** | `Unitree-Go2-Velocity`, `-Flat`, `-Flat-Direct` | `12` mapped / `12` gains (`step_dt: 0.02`) | `deploy/robots/go2/config/policy/velocity/v0/` |
| **Unitree R1** *(New)* | `Unitree-R1-Velocity`, `-Flat`, `-Flat-Direct` | `24` mapped / `31` SDK motor slots (`step_dt: 0.02`) | `deploy/robots/r1/config/policy/velocity/v0/` |
| **Unitree H2** *(New)* | `Unitree-H2-Velocity`, `-Flat`, `-Flat-Direct` | `29` mapped / `31` SDK motor slots (`step_dt: 0.02`) | `deploy/robots/h2/config/policy/velocity/v0/` |
| **Unitree As2** *(New)* | `Unitree-As2-Velocity`, `-Flat`, `-Flat-Direct` | `12` mapped / `12` gains (`step_dt: 0.02`) | `deploy/robots/as2/config/policy/velocity/v0/` |

## 2. Upstream Isaac Lab 3.0 Pitfalls & Included Tools

| Tool / Document | Upstream Issue Addressed | What It Verifies (Fail-Closed) | Path |
| --- | --- | --- | --- |
| **`isaaclab3.0` Branch & Deploy Auditor (`v1.1.0`)** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) (`746ccdfbd3`) | Verifies `isaaclab3.0` task IDs (`G1/Go2/R1/H2/As2`), `deploy.yaml` joint/motor slot dimensions (`R1: 24/31`, `H2: 29/31`), and sibling `policy.onnx` + `policy.onnx.data` weights (`exit 1` on defect) | [scripts/audit_isaaclab3_branch_and_deploy.py](scripts/audit_isaaclab3_branch_and_deploy.py) |
| **`.npz` Quaternion Order Auditor** | [`unitree_rl_lab#153`](https://github.com/unitreerobotics/unitree_rl_lab/pull/153) & [`#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Pure-stdlib `.npz`/`.npy` audit checking `quat_order == xyzw`, unit-norm tolerance, NaN/Inf, and mislabeled `wxyz` scalar columns (`exit 1` on defect) | [scripts/audit_npz_quat_order.py](scripts/audit_npz_quat_order.py) |
| **ONNX Runtime & Eigen UB Pre-Flight Scanner** | [`unitree_rl_lab#155`](https://github.com/unitreerobotics/unitree_rl_lab/pull/155) & [`#152`](https://github.com/unitreerobotics/unitree_rl_lab/pull/152) | Scans local `unitree_rl_lab` clones for unversioned `libonnxruntime.so` CMake targets missing on fresh clones and `auto ...toRotationMatrix().transpose()` dangling Eigen UB (`exit 1` on hit) | [scripts/preflight_onnxruntime_and_eigen.py](scripts/preflight_onnxruntime_and_eigen.py) |
| **Zero-Dependency Unit Test Suite** | Offline CI verification | **15 deterministic unit tests** covering all 5 `isaaclab3.0` robot deploy contracts, missing `policy.onnx.data`, `R1`/`H2` dimension/task checks, `xyzw` `.npz`, PR `#155`, and PR `#152` | [scripts/test_isaaclab3_migrator.py](scripts/test_isaaclab3_migrator.py) |
| **G1 / R1 / H2 / As2 Migration Checklist** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Per-model `PENDING` physical bench acceptance table covering transport, SDK tier, gantry/E-stop, and MuJoCo pre-flight gates | [docs/isaaclab3_migration_checklist.md](docs/isaaclab3_migration_checklist.md) |

### Quick Usage (Read-Only, Zero External Dependencies)

```bash
# 1. Run all 15 offline unit tests
python3 -m unittest discover -s scripts -v

# 2. Switch your upstream clone to the isaaclab3.0 branch and audit all 5 robots
git -C /path/to/unitree_rl_lab fetch origin isaaclab3.0 && git -C /path/to/unitree_rl_lab checkout isaaclab3.0
python3 scripts/audit_isaaclab3_branch_and_deploy.py --repo-root /path/to/unitree_rl_lab --robots g1_29dof go2 r1 h2 as2

# 3. Audit a motion/policy .npz archive for Isaac Lab 3.0 xyzw compatibility
python3 scripts/audit_npz_quat_order.py --npz /path/to/motion.npz --expected-order xyzw

# 4. Scan a cloned unitree_rl_lab tree for missing libonnxruntime.so (PR #155) & Eigen UB (PR #152)
python3 scripts/preflight_onnxruntime_and_eigen.py --repo-root /path/to/unitree_rl_lab
```

## 3. Verified Hardware Comparison Matrices

![Unitree G1 Trim & SDK2 Access Matrix](assets/diagram_01_g1_sdk2_matrix.webp)

![Unitree Quadrupeds Matrix (As2 EDU, B2, B2-W, Go2 EDU & Go2-W)](assets/diagram_04_quadrupeds_as2_b2_go2_matrix.webp)

![GUMA Robotics Global Hardware & 1-on-1 Coaching Flow](assets/diagram_02_guma_global_coaching_flow.webp)

## 4. Companion Unitree Open-Source Repositories (9-Repo Cluster)

- **Awesome Unitree Master Index (19 Official Repos + `compatibility.csv` + GitHub Pages)**: [awesome-unitree-sdk2-ros2](https://github.com/zbrteamo/awesome-unitree-sdk2-ros2)

- **Unitree SDK2 & CycloneDDS Doctor**: [unitree-sdk2-dds-doctor](https://github.com/zbrteamo/unitree-sdk2-dds-doctor)

- **Unitree URDF vs. MJCF Drift Auditor**: [unitree-urdf-mjcf-drift-auditor](https://github.com/zbrteamo/unitree-urdf-mjcf-drift-auditor)

- **Unitree XR Teleop Dataset Auditor**: [unitree-xr-teleop-dataset-auditor](https://github.com/zbrteamo/unitree-xr-teleop-dataset-auditor)

- **Unitree G1 EDU ROS 2 & Isaac Lab Quickstart**: [unitree-g1-ros2-isaaclab-quickstart](https://github.com/zbrteamo/unitree-g1-ros2-isaaclab-quickstart)

- **Unitree R1-7a SDK & Hand-Eye Calibration**: [unitree-r1-7a-hand-eye-calibration](https://github.com/zbrteamo/unitree-r1-7a-hand-eye-calibration)

- **Unitree Go2 EDU ROS 2 Starter**: [unitree-go2-edu-ros2-starter](https://github.com/zbrteamo/unitree-go2-edu-ros2-starter)

- **Multi-Model Developer Onboarding Notes**: [unitree-dev-onboarding-notes](https://github.com/zbrteamo/unitree-dev-onboarding-notes)

## 5. Honest Engineering Boundaries

- **Offline Audit vs. Real-Robot Verification**: Passing `audit_isaaclab3_branch_and_deploy.py`, `audit_npz_quat_order.py`, and `preflight_onnxruntime_and_eigen.py` confirms offline file and source hygiene only. Physical deployment on Unitree G1 EDU, R1, H2/H2-X, or As2 EDU remains `PENDING` until `unitree_mujoco` DDS dry-run, overhead gantry, and hardware E-stop verification pass on site.

- **Platform Scope**: Consumer Unitree G1 AIR and Go2 AIR/PRO lack full low-level `unitree_sdk2` access; Unitree Go2 / Go2-W factory WebRTC stacks are excluded from remote SSH fleet automation; standalone **Unitree R1-7a** uses `unitreerobotics/r1-7a_sdk` (Ubuntu 20.04+ C++ serial) rather than humanoid `unitree_sdk2`; Unitree H2 / H2-X target full-size bipedal research and static flagship display rather than commercial choreography.

- **Simulation Pool & PoC Scope**: The `140,946` motion clips in **GUMA Motion Studio** are a MuJoCo + SONIC v1.1 simulation-screened pool rather than individually real-robot-tested clips; dual-arm autonomous manipulation remains scoped R&D/PoC under **GUMA Embodied Brain**.

## 6. Releases, Engineering Guides & 1-on-1 Onboarding

- **Download Verified `v1.1.0` Release Assets (`isaaclab3.0` R1/H2/As2 Auditor & 15/15 Unit-Test Output)**: <https://github.com/zbrteamo/unitree-isaaclab3-sim2real-migrator/releases/tag/v1.1.0>

- **Unitree As2 / As2 EDU Official Industrial Quadruped Platform & Specs**: <https://www.lllrobots.com/en/as2.html?utm_source=github&utm_medium=release_v1_1_0&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Unitree Isaac Lab 3.0 Migration & ONNX Runtime Sim-to-Real Guide**: <https://www.lllrobots.com/en/insights/unitree-isaac-lab-3-0-migration-onnxruntime-sim2real-guide.html?utm_source=github&utm_medium=release_v1_1_0&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Unitree G1 Isaac Lab Sim-to-Real Coaching Guide**: <https://www.lllrobots.com/en/insights/unitree-g1-isaac-lab-sim2real-coaching.html?utm_source=github&utm_medium=referral&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Unitree R1 vs. G1 Developer Buying Guide**: <https://www.lllrobots.com/en/insights/unitree-r1-vs-g1-developer-buying-guide.html?utm_source=github&utm_medium=referral&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Get an itemized Unitree complete-robot quote + 1-on-1 engineering onboarding**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=release_v1_1_0&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **WhatsApp Business (Direct Engineering Desk)**: [+86 199 0379 9558](https://wa.me/8619903799558)

## 7. License

All Python scripts and tests are licensed under the **MIT License** ([`LICENSE`](LICENSE)). Written documentation (`README.md` and `docs/`) is licensed under **CC BY 4.0** ([`LICENSE-DOCS.md`](LICENSE-DOCS.md)). Contains zero credentials, internal hosts, or customer data.
