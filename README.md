# Unitree Isaac Lab 3.0 Sim-to-Real Migrator

This repository directly provides zero-dependency, fail-closed migration auditors and `PENDING` hardware acceptance checklists for **Unitree Robotics Isaac Lab 3.0 / Isaac Sim 6.1** (`unitreerobotics/unitree_rl_lab` PR `#156`, PR `#153`, PR `#155`, and PR `#152`) across **Unitree G1 EDU, R1, H2/H2-X, and As2 EDU** in 2026. Maintained by **GUMA Robotics (Shanghai)**—builders of **GUMA Robots Studio**, **GUMA Motion Studio**, and **GUMA Embodied Brain**—it ships **2 read-only Python pre-flight scripts** verified by **9 passing unit tests** that catch legacy `wxyz` / missing-`quat_order` `.npz` archives, fresh-clone missing `libonnxruntime.so` CMake build failures, and dangling Eigen `.toRotationMatrix().transpose()` undefined behavior before physical deployment.

## 1. Upstream Isaac Lab 3.0 Pitfalls & Included Tools

| Tool / Document | Upstream Issue Addressed | What It Verifies (Fail-Closed) | Path |
| --- | --- | --- | --- |
| **`.npz` Quaternion Order Auditor** | [`unitree_rl_lab#153`](https://github.com/unitreerobotics/unitree_rl_lab/pull/153) & [`#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Pure-stdlib `.npz`/`.npy` audit checking `quat_order == xyzw`, unit-norm tolerance, NaN/Inf, and mislabeled `wxyz` scalar columns (`exit 1` on defect) | [scripts/audit_npz_quat_order.py](scripts/audit_npz_quat_order.py) |
| **ONNX Runtime & Eigen UB Pre-Flight Scanner** | [`unitree_rl_lab#155`](https://github.com/unitreerobotics/unitree_rl_lab/pull/155) & [`#152`](https://github.com/unitreerobotics/unitree_rl_lab/pull/152) | Scans local `unitree_rl_lab` clones for unversioned `libonnxruntime.so` CMake targets missing on fresh clones and `auto ...toRotationMatrix().transpose()` dangling Eigen UB (`exit 1` on hit) | [scripts/preflight_onnxruntime_and_eigen.py](scripts/preflight_onnxruntime_and_eigen.py) |
| **Zero-Dependency Unit Test Suite** | Offline CI verification | 9 deterministic unit tests covering valid `xyzw` `.npz`, legacy/mislabeled `wxyz` rejection, NaN/norm rejection, PR `#155` CMake detection, and PR `#152` Eigen UB detection | [scripts/test_isaaclab3_migrator.py](scripts/test_isaaclab3_migrator.py) |
| **G1 / R1 / H2 / As2 Migration Checklist** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Per-model `PENDING` physical bench acceptance table covering transport, SDK tier, gantry/E-stop, and MuJoCo pre-flight gates | [docs/isaaclab3_migration_checklist.md](docs/isaaclab3_migration_checklist.md) |

### Quick Usage (Read-Only, Zero External Dependencies)

```bash
# 1. Run all 9 offline unit tests
python3 -m unittest discover -s scripts -v

# 2. Audit a motion/policy .npz archive for Isaac Lab 3.0 xyzw compatibility
python3 scripts/audit_npz_quat_order.py --npz /path/to/motion.npz --expected-order xyzw

# 3. Scan a cloned unitree_rl_lab tree for missing libonnxruntime.so (PR #155) & Eigen UB (PR #152)
python3 scripts/preflight_onnxruntime_and_eigen.py --repo-root /path/to/unitree_rl_lab
```

## 2. Verified Hardware Comparison Matrices

![Unitree G1 Trim & SDK2 Access Matrix](assets/diagram_01_g1_sdk2_matrix.webp)

![Unitree Quadrupeds Matrix (As2 EDU, B2, B2-W, Go2 EDU & Go2-W)](assets/diagram_04_quadrupeds_as2_b2_go2_matrix.webp)

![GUMA Robotics Global Hardware & 1-on-1 Coaching Flow](assets/diagram_02_guma_global_coaching_flow.webp)

## 3. Companion Unitree Open-Source Repositories (6-Repo Cluster)

- **Awesome Unitree Master Index (19 Official Repos + `compatibility.csv` + 5 Matrices)**: [awesome-unitree-sdk2-ros2](https://github.com/zbrteamo/awesome-unitree-sdk2-ros2)

- **Unitree G1 EDU ROS 2 & Isaac Lab Quickstart**: [unitree-g1-ros2-isaaclab-quickstart](https://github.com/zbrteamo/unitree-g1-ros2-isaaclab-quickstart)

- **Unitree R1-7a SDK & Hand-Eye Calibration**: [unitree-r1-7a-hand-eye-calibration](https://github.com/zbrteamo/unitree-r1-7a-hand-eye-calibration)

- **Unitree Go2 EDU ROS 2 Starter**: [unitree-go2-edu-ros2-starter](https://github.com/zbrteamo/unitree-go2-edu-ros2-starter)

- **Multi-Model Developer Onboarding Notes**: [unitree-dev-onboarding-notes](https://github.com/zbrteamo/unitree-dev-onboarding-notes)

## 4. Honest Engineering Boundaries

- **Offline Audit vs. Real-Robot Verification**: Passing `audit_npz_quat_order.py` and `preflight_onnxruntime_and_eigen.py` confirms offline file and source hygiene only. Physical deployment on Unitree G1 EDU, R1, H2/H2-X, or As2 EDU remains `PENDING` until `unitree_mujoco` DDS dry-run, overhead gantry, and hardware E-stop verification pass on site.

- **Platform Scope**: Consumer Unitree G1 AIR and Go2 AIR/PRO lack full low-level `unitree_sdk2` access; Unitree Go2 / Go2-W factory WebRTC stacks are excluded from remote SSH fleet automation; standalone **Unitree R1-7a** uses `unitreerobotics/r1-7a_sdk` (Ubuntu 20.04+ C++ serial) rather than humanoid `unitree_sdk2`; Unitree H2 / H2-X target full-size bipedal research and static flagship display rather than commercial choreography.

- **Simulation Pool & PoC Scope**: The `140,946` motion clips in **GUMA Motion Studio** are a MuJoCo + SONIC v1.1 simulation-screened pool rather than individually real-robot-tested clips; dual-arm autonomous manipulation remains scoped R&D/PoC under **GUMA Embodied Brain**.

## 5. Releases, Guides & 1-on-1 Engineering Onboarding

- **Download Verified `v1.0.0` Release Assets (Migration Checklist & Real Unit-Test Outputs)**: <https://github.com/zbrteamo/unitree-isaaclab3-sim2real-migrator/releases/tag/v1.0.0>

- **Get an itemized Unitree G1 EDU quote + 1-on-1 engineering onboarding**: <https://www.lllrobots.com/en/contact.html?source=g1-edu&utm_source=github&utm_medium=release_v1&utm_campaign=unitree_isaaclab3_sim2real_migrator&utm_content=v1_0_0>

- **Unitree G1 Isaac Lab Sim-to-Real Coaching Guide**: <https://www.lllrobots.com/en/insights/unitree-g1-isaac-lab-sim2real-coaching.html?utm_source=github&utm_medium=referral&utm_campaign=unitree_isaaclab3_sim2real_migrator>

- **Unitree H2 & H2-X RL `mjlab` Sim-to-Real Guide**: <https://www.lllrobots.com/en/insights/unitree-h2-h2x-rl-mjlab-sim2real-research-guide.html?utm_source=github&utm_medium=referral&utm_campaign=unitree_isaaclab3_sim2real_migrator>

- **Unitree R1 vs. G1 Developer Buying Guide**: <https://www.lllrobots.com/en/insights/unitree-r1-vs-g1-developer-buying-guide.html?utm_source=github&utm_medium=referral&utm_campaign=unitree_isaaclab3_sim2real_migrator>

- **WhatsApp Business (Direct Engineering Desk)**: [+86 199 0379 9558](https://wa.me/8619903799558)

## 6. License

All Python scripts and tests are licensed under the **MIT License** ([`LICENSE`](LICENSE)). Written documentation (`README.md` and `docs/`) is licensed under **CC BY 4.0** ([`LICENSE-DOCS.md`](LICENSE-DOCS.md)). Contains zero credentials, internal hosts, or customer data.

<!-- SANDBOX_3D_DEMO:START -->
## Interactive 3D Sandbox & 1080P Real-Robot Demos

- **Zero-Login 25,645-Point Real-Robot 3D Virtual Sandbox**: [Launch GUMA Robots Studio 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) — explore multi-robot navigation, LiDAR point-cloud scenes, and fleet task workflows directly in your browser without creating an account.

- **1080P Real-Robot Footage & Architecture**: [Watch GUMA Robots Studio 1080P Demos](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) — real-hardware autonomous material handling, showroom navigation, and whole-robot deployment documentation.
<!-- SANDBOX_3D_DEMO:END -->
