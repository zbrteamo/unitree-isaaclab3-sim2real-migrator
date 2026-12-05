# Unitree Isaac Lab 3.0 & SuperMimic H2X Sim-to-Real Migrator (`v1.2.0`)

This repository directly provides zero-dependency, fail-closed offline migration and deployment auditors for **Unitree Isaac Lab 3.0** (`unitreerobotics/unitree_rl_lab` PR `#156` `746ccdfbd3`) and **SuperMimic H2X** (`unitreerobotics/unitree_rl_mjlab@supermimic` `e37cf27829`) across **Unitree G1-29dof EDU, Go2 EDU, R1, H2/H2-X, and As2 EDU** in 2026. Maintained by **GUMA Robotics (Shanghai)**—builders of **GUMA Robots Studio**, **GUMA Motion Studio**, and **GUMA Embodied Brain**—`v1.2.0` ships **4 read-only Python pre-flight auditors** verified by **26 passing unit tests** covering SuperMimic H2X `31-DOF` (`23 CTRL + 8 HELD`) deploy contracts, `1590`-dim ONNX I/O, `.npz` tensor shapes, `isaaclab3.0` tasks, and Eigen UB.

<!-- TOP_SANDBOX_3D_CTA:START -->
## Day-0 SuperMimic H2-X Guide, 3D Sandbox & 1080P Demos

- **Day-0 Wave-14 SuperMimic H2-X Deploy Guide (`v1.2.0` Companion)**: [Read the Unitree H2-X SuperMimic & mjlab GenCoord Deploy Guide](https://www.lllrobots.com/en/insights/unitree-h2x-supermimic-mjlab-gencoord-deploy-guide.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — full code-verified breakdown of `unitree_rl_mjlab@supermimic` (`e37cf27829`), `31-DOF` (`23 CTRL + 8 HELD`) joint mapping, `1590`-dim ONNX I/O, and `NpzReader.h`.

- **Unitree H2 / H2X `unitree_rl_mjlab` & Sim-to-Real Research Guide**: [Read the Unitree H2 / H2X RL & Sim-to-Real Engineering Guide](https://www.lllrobots.com/en/insights/unitree-h2-h2x-rl-mjlab-sim2real-research-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) — architecture, `31-DOF` joint-map boundaries, and MuJoCo-to-hardware preflight checks for full-size Unitree bipedal research platforms.

- **Zero-Login 25,645-Point Real-Robot 3D Virtual Sandbox**: [Launch GUMA Robots Studio 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — inspect multi-robot LiDAR point-cloud scenes, navigation paths, and fleet workflows directly in your browser with zero account signup.

- **1080P Motion & Autonomous Console Walkthroughs**: [Explore GUMA Motion Studio 1080P Demos](https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) (`140,966` SONIC 1.1 motion library & choreography pipeline) · [Watch GUMA Robots Studio 1080P Demos](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator)
<!-- TOP_SANDBOX_3D_CTA:END -->

## 1. What's New in `v1.2.0` (`unitree_rl_mjlab@supermimic` `e37cf27829` H2X Deploy Auditor)

On `2026-12-05`, `unitreerobotics/unitree_rl_mjlab` pushed commit [`e37cf27829`](https://github.com/unitreerobotics/unitree_rl_mjlab/commit/e37cf27829) (`add h2x supermimic deploy`) on the `supermimic` branch, shipping a complete C++ motion-tracking controller (`deploy/robots/h2x/src/State_Track.cpp`, `NpzReader.h`, `params/deploy.yaml`). `v1.2.0` adds **`scripts/audit_supermimic_h2x_deploy.py`** (+ 11 offline unit tests, verified PASS against real upstream `e37cf27829` `deploy.yaml` and `13,062`-frame `walk1_subject2.npz`):

| H2X SuperMimic Contract (`e37cf27829`) | Verified Requirement | What `audit_supermimic_h2x_deploy.py` Catches (Fail-Closed) |
| --- | --- | --- |
| **31-DOF `joint_ids_map` & Gains** | Permutation of `0..30` (`head [15,16] -> motor slots [29,30]`, `arms [17..30] -> [15..28]`), `step_dt=0.02` | Miswired head/arm motor slots, non-bijection maps, wrong array lengths, non-positive `stiffness`/`damping` |
| **Disjoint `23 CTRL + 8 HELD = 31`** | `actions.JointPositionAction.joint_ids` (`23`) + `held_joint_ids: [15,16,21,22,23,28,29,30]` (`8`) | Overlapping CTRL/HELD joints, uncovered joints, `scale`/`offset` length != `23` |
| **ONNX I/O & `.onnx.data` Pairing** | Input `obs` (`1590` = `910` 10-frame history + `680` goal window), `time_step` (`1`), output `actions` (`23`) | Pure-stdlib protobuf parser catching wrong `obs`/`actions` dims, unresolved Git LFS pointers, or missing `.onnx.data` |
| **Reference `.npz` (`State_Track.cpp`)** | `root_pos_w [N,3]`, `root_quat_w [N,4]`, `joint_pos [N,31]`, `joint_vel [N,31]`, `<f4`, `fps=50` | Catches `float64` saves (breaks `NpzReader::as<float>()`), wrong DOF/FPS, `<10` frames, non-unit quaternions; supports `fortran_order=True` (`NpzReader.h:141-160`) |

## 2. Isaac Lab 3.0 (`unitree_rl_lab` PR `#156` `746ccdfbd3`) & All 4 Auditors

<!-- WAVE12_DAY0_GUIDE:START -->
> **Day-0 Engineering Deep Dive**: Read the full code-verified walkthrough covering `unitree_rl_lab` PR `#156` (`R1`/`H2`/`As2` ONNX + `deploy.yaml` dimensions) and `unitree_sim_isaaclab` Launcher + MCP Server handshake → **[Unitree R1, H2 & As2 Isaac Lab 3.0 + MCP Server Guide](https://www.lllrobots.com/en/insights/unitree-r1-h2-as2-isaac-lab-3-0-mcp-server-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator)**
<!-- WAVE12_DAY0_GUIDE:END -->

| Tool / Document | Upstream Reference | What It Verifies (Zero Dependencies, Fail-Closed) | Path |
| --- | --- | --- | --- |
| **SuperMimic H2X Deploy Auditor (`v1.2.0`)** | [`unitree_rl_mjlab@e37cf27829`](https://github.com/unitreerobotics/unitree_rl_mjlab/commit/e37cf27829) | Audits H2X `31-DOF` `joint_ids_map`, disjoint `23 CTRL + 8 HELD`, ONNX `obs=1590 / actions=23` + `.onnx.data`, and `.npz` float32/Fortran-order/50Hz tensors (`exit 1` on defect) | [scripts/audit_supermimic_h2x_deploy.py](scripts/audit_supermimic_h2x_deploy.py) · [11 tests](scripts/test_supermimic_h2x_deploy.py) |
| **`isaaclab3.0` Branch & Deploy Auditor (`v1.1.0`)** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) (`746ccdfbd3`) | Verifies `isaaclab3.0` task IDs (`G1/Go2/R1/H2/As2`), `deploy.yaml` joint/motor slot dimensions (`R1: 24/31`, `H2: 29/31`), and sibling `policy.onnx` + `policy.onnx.data` weights | [scripts/audit_isaaclab3_branch_and_deploy.py](scripts/audit_isaaclab3_branch_and_deploy.py) |
| **`.npz` Quaternion Order Auditor** | [`unitree_rl_lab#153`](https://github.com/unitreerobotics/unitree_rl_lab/pull/153) & [`#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Pure-stdlib `.npz`/`.npy` audit checking `quat_order == xyzw`, unit-norm tolerance, NaN/Inf, and mislabeled `wxyz` scalar columns | [scripts/audit_npz_quat_order.py](scripts/audit_npz_quat_order.py) |
| **ONNX Runtime & Eigen UB Scanner** | [`unitree_rl_lab#155`](https://github.com/unitreerobotics/unitree_rl_lab/pull/155) & [`#152`](https://github.com/unitreerobotics/unitree_rl_lab/pull/152) | Scans local clones for unversioned `libonnxruntime.so` CMake targets and `auto ...toRotationMatrix().transpose()` dangling Eigen UB | [scripts/preflight_onnxruntime_and_eigen.py](scripts/preflight_onnxruntime_and_eigen.py) |
| **Zero-Dependency Unit Test Suites** | Offline CI verification | **26 deterministic unit tests** (`15` Isaac Lab 3.0 + `11` SuperMimic H2X) passing with zero external packages | [test_isaaclab3_migrator.py](scripts/test_isaaclab3_migrator.py) · [test_supermimic_h2x_deploy.py](scripts/test_supermimic_h2x_deploy.py) |
| **G1 / R1 / H2 / As2 Migration Checklist** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Per-model `PENDING` physical bench acceptance table covering transport, SDK tier, gantry/E-stop, and MuJoCo pre-flight gates | [docs/isaaclab3_migration_checklist.md](docs/isaaclab3_migration_checklist.md) |

### Quick Usage (Read-Only, Zero External Dependencies)

```bash
# 1. Run all 26 offline unit tests (15 Isaac Lab 3.0 + 11 SuperMimic H2X)
python3 -m unittest discover -s scripts -p "test_*.py" -v

# 2. Audit a SuperMimic H2X deploy bundle (deploy.yaml + policy.onnx + motion .npz)
python3 scripts/audit_supermimic_h2x_deploy.py --policy-dir /path/to/unitree_rl_mjlab/deploy/robots/h2x/config/policy/mimic/walk1_subject2

# 3. Audit deploy.yaml + motion .npz only (before downloading model.zip)
python3 scripts/audit_supermimic_h2x_deploy.py --deploy-yaml params/deploy.yaml --npz params/walk1_subject2.npz

# 4. Audit unitree_rl_lab@isaaclab3.0 across all 5 robots (G1/Go2/R1/H2/As2)
python3 scripts/audit_isaaclab3_branch_and_deploy.py --repo-root /path/to/unitree_rl_lab --robots g1_29dof go2 r1 h2 as2
```

## 3. Verified Hardware Comparison Matrices

![Unitree G1 Trim & SDK2 Access Matrix](assets/diagram_01_g1_sdk2_matrix.webp)

![Unitree Quadrupeds Matrix (As2 EDU, B2, B2-W, Go2 EDU & Go2-W)](assets/diagram_04_quadrupeds_as2_b2_go2_matrix.webp)

![GUMA Robotics Global Hardware & 1-on-1 Coaching Flow](assets/diagram_02_guma_global_coaching_flow.webp)

## 4. Companion Unitree Open-Source Repositories (9-Repo Cluster)

- **Awesome Unitree Master Index (40 EN Guides + 9 Open-Source Repos + GitHub Pages)**: [awesome-unitree-sdk2-ros2](https://github.com/zbrteamo/awesome-unitree-sdk2-ros2) · [GitHub Pages](https://zbrteamo.github.io/awesome-unitree-sdk2-ros2/)

- **Unitree SDK2 & CycloneDDS Doctor**: [unitree-sdk2-dds-doctor](https://github.com/zbrteamo/unitree-sdk2-dds-doctor)

- **Unitree URDF vs. MJCF Drift Auditor**: [unitree-urdf-mjcf-drift-auditor](https://github.com/zbrteamo/unitree-urdf-mjcf-drift-auditor)

- **Unitree XR Teleop & `unitree_lerobot` Dataset Auditor (`v1.1.0`)**: [unitree-xr-teleop-dataset-auditor](https://github.com/zbrteamo/unitree-xr-teleop-dataset-auditor)

- **Unitree R1-7a Hand-Eye Calibration (`v1.1.0`)**: [unitree-r1-7a-hand-eye-calibration](https://github.com/zbrteamo/unitree-r1-7a-hand-eye-calibration)

- **G1 / Go2 Starters & Onboarding Notes**: [unitree-g1-ros2-isaaclab-quickstart](https://github.com/zbrteamo/unitree-g1-ros2-isaaclab-quickstart) · [unitree-go2-edu-ros2-starter](https://github.com/zbrteamo/unitree-go2-edu-ros2-starter) · [unitree-dev-onboarding-notes](https://github.com/zbrteamo/unitree-dev-onboarding-notes)

## 5. Honest Engineering Boundaries

- **Offline Audit vs. Real-Robot Verification**: Passing `audit_supermimic_h2x_deploy.py`, `audit_isaaclab3_branch_and_deploy.py`, `audit_npz_quat_order.py`, and `preflight_onnxruntime_and_eigen.py` confirms offline file, contract, and source hygiene only. Physical deployment on Unitree G1 EDU, R1, H2/H2-X, or As2 EDU remains `PENDING` until `unitree_mujoco` DDS dry-run, overhead gantry, and hardware E-stop verification pass on site.

- **Platform Scope**: Consumer Unitree G1 AIR and Go2 AIR/PRO lack full low-level `unitree_sdk2` access; Unitree Go2 / Go2-W factory WebRTC stacks are excluded from remote SSH fleet automation; Unitree H2 / H2-X target full-size bipedal research and static flagship display rather than commercial choreography.

- **Simulation Pool & PoC Scope**: The `140,966` SONIC 1.1 motion clips in **GUMA Motion Studio** are a simulation-screened pool rather than individually real-robot-tested clips; dual-arm autonomous manipulation remains scoped R&D/PoC under **GUMA Embodied Brain**.

## 6. Releases, Engineering Guides & 1-on-1 Onboarding

- **Download Verified `v1.2.0` Release Assets (`SuperMimic H2X` + `isaaclab3.0` Auditors & 26/26 Unit-Test Output)**: <https://github.com/zbrteamo/unitree-isaaclab3-sim2real-migrator/releases/tag/v1.2.0>

- **Unitree H2 / H2X `unitree_rl_mjlab` & Sim-to-Real Research Guide**: <https://www.lllrobots.com/en/insights/unitree-h2-h2x-rl-mjlab-sim2real-research-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Explore GUMA Motion Studio (1080P Choreography & Motion Library Console)**: <https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Unitree Isaac Lab 3.0 Migration & ONNX Runtime Sim-to-Real Guide**: <https://www.lllrobots.com/en/insights/unitree-isaac-lab-3-0-migration-onnxruntime-sim2real-guide.html?utm_source=github&utm_medium=release_v1_2_0&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Get an itemized Unitree complete-robot quote + 1-on-1 engineering onboarding**: <https://www.lllrobots.com/en/contact.html?source=h2-edu&utm_source=github&utm_medium=release_v1_2_0&utm_campaign=unitree-isaaclab3-sim2real-migrator#rfq-form>

- **WhatsApp Business (Direct Engineering Desk)**: [+86 199 0379 9558](https://wa.me/8619903799558)

## 7. License

All Python scripts and tests are licensed under the **MIT License** ([`LICENSE`](LICENSE)). Written documentation (`README.md` and `docs/`) is licensed under **CC BY 4.0** ([`LICENSE-DOCS.md`](LICENSE-DOCS.md)). Contains zero credentials, internal hosts, or customer data.
