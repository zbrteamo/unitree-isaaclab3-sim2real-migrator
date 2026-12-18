# Unitree Isaac Lab 3.0 & SuperMimic H2X Sim-to-Real Migrator (`v1.2.1`)

<!-- JIFUBAO_TOP_DESK:START -->
> **Overseas New Unitree / Event Rental (EXW-DDP, custom quote · `400-160-6010`)**: [**Wholesale Quote**](https://www.lllrobots.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-isaaclab3-sim2real-migrator) | [**Event Rental**](https://www.lllrobots.com/en/services/robot-rental.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-isaaclab3-sim2real-migrator) *(H1-2/H2/H2-X for research & static display only; stage choreography uses G1/R1)*
> **48-Pt Inspected Used Unitree Export (`400-110-1606`)**: [**JiFuBao (`robotandpet.com`)**](https://robotandpet.com/guides/brand-unitree.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-isaaclab3-sim2real-migrator) — live Shanghai bench-test video & battery health logs
> **Custom Enterprise Dev & Shanghai Tech Tour**: [**University Lab Sim2Real & DAQ Center**](https://www.lllrobots.com/daq.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-isaaclab3-sim2real-migrator) | [**Book Shanghai Showroom / Overseas Tech Tour**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top15&utm_campaign=unitree-isaaclab3-sim2real-migrator)
<!-- JIFUBAO_TOP_DESK:END -->

This repository directly provides zero-dependency, fail-closed offline migration and deployment auditors for **Unitree Isaac Lab 3.0** (`unitreerobotics/unitree_rl_lab` PR `#156` `746ccdfbd3`) and **SuperMimic H2-X (25p9)** (`unitreerobotics/unitree_rl_mjlab@supermimic` `9cbbefdbbd` & legacy `e37cf27829`) across **Unitree G1-29dof EDU, Go2 EDU, R1, H2/H2-X, and As2 EDU** in 2026. Maintained by **GUMA Robotics (Shanghai)**—builders of **Robots Studio**, **Motion Studio**, and **DAQ Center**—`v1.2.1` ships **4 read-only Python auditors** verified by **33 passing unit tests** covering `State_SuperMimic.cpp` ONNX `metadata_props`, duplicate `FSM.SuperMimic_common` keys, legacy `31-DOF` bundles, and Eigen UB.

<!-- GUMA_OFFICIAL_STUDIO_BANNER:START -->
<div align="center">
  <a href="https://github.com/guma-robots/guma-unitree-devkit">
    <img src="https://www.lllrobots.com/assets/github-media/hero_banner_guma_unitree.png" alt="GUMA Unitree Toolkit — Real Unitree G1, H2-X, As2-W &amp; B2-Ex Open-Source Stack" width="100%">
  </a>
  <p>
    <strong>⭐ Upgrade to the All-in-One <a href="https://github.com/guma-robots/guma-unitree-devkit">GUMA Unitree Toolkit (<code>guma-unitree-devkit</code>)</a> — 8 Real-Robot Demo GIFs &amp; 1-Command CLI</strong><br>
    Unitree G1 Stage Choreography · G1-Boxing Battle · Autonomous Box Carrying · Quest 3 Whole-Body Teleop · 9-Layer Semantic SLAM · As2-W / B2-Ex Oilfield Patrol
  </p>
  <p>
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><strong>⭐ Star guma-unitree-devkit</strong></a> ·
    <a href="https://github.com/guma-robots"><strong>GitHub Org (guma-robots)</strong></a> ·
    <a href="https://guma-robots.github.io/?utm_source=github&utm_medium=readme_banner_v2&utm_campaign=unitree-isaaclab3-sim2real-migrator"><strong>Open-Source Hub</strong></a> ·
    <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_banner_v2&utm_campaign=unitree-isaaclab3-sim2real-migrator"><strong>Zero-Login 3D Sandbox</strong></a>
  </p>
  <sub>Production consoles for genuine Unitree whole robots: <strong>Robots Studio</strong> &amp; <strong>Motion Studio</strong></sub>
</div>
<!-- GUMA_OFFICIAL_STUDIO_BANNER:END -->

<!-- R46_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_nav_avoidance_v05.webp" alt="Unitree Sim2Real navigation field deployment 2026"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-isaaclab3-sim2real-migrator">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_g1_boxing_sparring.webp" alt="Unitree G1 whole-body dynamic hardware test 2026"><br><sub><strong>Live Fleet &amp; 48-Pt Used Check</strong> · <a href="https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-isaaclab3-sim2real-migrator">JiFuBao 48-Pt Audit</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>python3 -m unittest discover -s tests && python3 -m src.audit_isaaclab --help 2>/dev/null || ls -la</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-isaaclab3-sim2real-migrator"><strong>Open DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-isaaclab3-sim2real-migrator"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-isaaclab3-sim2real-migrator"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/?utm_source=github&utm_medium=readme_r46&utm_campaign=unitree-isaaclab3-sim2real-migrator"><strong>JiFuBao Used Catalog</strong></a></p>
</div>
<!-- R46_2026_VISUAL_HERO:END -->

<!-- TOP_SANDBOX_3D_CTA:START -->
## Day-0 SuperMimic H2-X Guide, 3D Sandbox & 1080P Demos

- **Day-0 Wave-14 SuperMimic H2-X Deploy Guide (`v1.2.1` Companion)**: [Read the Unitree H2-X SuperMimic & mjlab GenCoord Deploy Guide](https://www.lllrobots.com/en/insights/unitree-h2x-supermimic-mjlab-gencoord-deploy-guide.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — full code-verified breakdown of `unitree_rl_mjlab@supermimic` (`9cbbefdbbd` `State_SuperMimic.cpp` + legacy `e37cf27829`), `31-DOF` (`23 CTRL + 8 HELD`) joint mapping, ONNX `metadata_props`, and YAML safety guards.

- **Unitree H2 / H2X `unitree_rl_mjlab` & Sim-to-Real Research Guide**: [Read the Unitree H2 / H2X RL & Sim-to-Real Engineering Guide](https://www.lllrobots.com/en/insights/unitree-h2-h2x-rl-mjlab-sim2real-research-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) — architecture, `31-DOF` joint-map boundaries, and MuJoCo-to-hardware preflight checks for full-size Unitree bipedal research platforms.

- **Zero-Login Real-Robot 3D Virtual Sandbox**: [Launch Robots Studio 3D Sandbox](https://www.lllrobots.com/studio-demo/?lang=en&utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) — inspect multi-robot LiDAR point-cloud scenes, navigation paths, and fleet workflows directly in your browser with zero account signup.

- **1080P Motion & Autonomous Console Walkthroughs**: [Explore Motion Studio 1080P Demos](https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator) (simulation-screened MuJoCo Sim2Real v1.1 motion library & choreography pipeline) · [Watch Robots Studio 1080P Demos](https://www.lllrobots.com/en/studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator)
<!-- TOP_SANDBOX_3D_CTA:END -->

## 1. What's New in `v1.2.1` (`unitree_rl_mjlab@supermimic` `9cbbefdbbd` Rewrite + Legacy `e37cf27829`)

On `2026-12-07`, `unitreerobotics/unitree_rl_mjlab` force-pushed commit [`9cbbefdbbd`](https://github.com/unitreerobotics/unitree_rl_mjlab/commit/9cbbefdbbd) (`supermimic` branch), replacing `State_Track.cpp` + `NpzReader.h` + `params/deploy.yaml` with **`deploy/robots/h2x/src/State_SuperMimic.cpp`** reading gains, joint names, default positions, and action scales directly from ONNX `ModelProto.metadata_props` and routing FSM safety/gain overrides via `deploy/robots/h2x/config/config.yaml`. `v1.2.1` upgrades **`scripts/audit_supermimic_h2x_deploy.py`** (+ **7 new unit tests, 33/33 total PASS**) while remaining 100% backward-compatible with legacy `e37cf27829`:

| H2-X (25p9) SuperMimic Contract | Verified Requirement (`9cbbefdbbd` & Legacy `e37cf27829`) | What `audit_supermimic_h2x_deploy.py` Catches (Fail-Closed) |
| --- | --- | --- |
| **Duplicate YAML Sibling Keys (`9cbbefdbbd`)** | Every YAML mapping block in `config.yaml` must have unique sibling keys (`yaml-cpp` silently overwrites earlier blocks) | Verified on real upstream `9cbbefdbbd` `deploy/robots/h2x/config/config.yaml`: catches duplicate **`FSM.SuperMimic_common` at lines `[120, 146]`** (`exit 1`) so edits to the first block are never silently dropped |
| **`State_SuperMimic` Safety & Gain Overrides (`9cbbefdbbd`)** | `direct_reference_joints` must be policy-controlled joints (no wrists/head); `gain_override` `[kp, kd]` must use valid `kSdkNames[31]` with `kp>0, kd>=0`; `ref_deviation` safety fields valid | Rejects held wrists/head in `direct_reference_joints`, unknown joint names, non-positive `kp` or negative `kd`, invalid `ref_deviation.grav_z` / `frames` / `grace_ticks`, and missing `SuperMimic` FSM states |
| **ONNX `metadata_props` (`9cbbefdbbd`)** | `ModelProto.metadata_props` (field 14): `joint_names` (`31`), `joint_stiffness` (`31`), `joint_damping` (`31`), `default_joint_pos` (`31`), `action_scale` (`23`) matching `kSdkNames[31]` | Pure-stdlib protobuf parser inspecting `metadata_props` + I/O dims + unresolved Git LFS pointers + missing `.onnx.data` external weights (`--require-onnx-metadata`) |
| **Legacy `e37cf27829` (`State_Track.cpp` + `.npz`)** | `31-DOF` `joint_ids_map` (`23 CTRL + 8 HELD`), `obs=1590 / actions=23`, `<f4` `fps=50` `.npz` (`root_pos_w`, `root_quat_w`, `joint_pos`, `joint_vel`) | Full backward compatibility via `--policy-dir` / `--deploy-yaml` / `--npz`, verified PASS on real `13,062`-frame Fortran-order `synthetic_biped_gait_demo.npz` (`NpzReader.h:141-160`) |

## 2. Isaac Lab 3.0 (`unitree_rl_lab` PR `#156` `746ccdfbd3`) & All 4 Auditors

<!-- WAVE12_DAY0_GUIDE:START -->
> **Day-0 Engineering Deep Dive**: Read the full code-verified walkthrough covering `unitree_rl_lab` PR `#156` (`R1`/`H2`/`As2` ONNX + `deploy.yaml` dimensions) and `unitree_sim_isaaclab` Launcher + MCP Server handshake -> **[Unitree R1, H2 & As2 Isaac Lab 3.0 + MCP Server Guide](https://www.lllrobots.com/en/insights/unitree-r1-h2-as2-isaac-lab-3-0-mcp-server-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator)**
<!-- WAVE12_DAY0_GUIDE:END -->

| Tool / Document | Upstream Reference | What It Verifies (Zero Dependencies, Fail-Closed) | Path |
| --- | --- | --- | --- |
| **SuperMimic H2X Deploy Auditor (`v1.2.1`)** | [`unitree_rl_mjlab@9cbbefdbbd`](https://github.com/unitreerobotics/unitree_rl_mjlab/commit/9cbbefdbbd) & [`e37cf27829`](https://github.com/unitreerobotics/unitree_rl_mjlab/commit/e37cf27829) | Audits `9cbbefdbbd` `config.yaml` duplicate YAML keys (`FSM.SuperMimic_common` L120/L146), `direct_reference_joints` / `gain_override` / `ref_deviation`, ONNX `metadata_props`, plus legacy `31-DOF` (`23 CTRL + 8 HELD`) & `.npz` bundles (`exit 1` on defect) | [scripts/audit_supermimic_h2x_deploy.py](scripts/audit_supermimic_h2x_deploy.py) · [18 tests](scripts/test_supermimic_h2x_deploy.py) |
| **`isaaclab3.0` Branch & Deploy Auditor (`v1.1.0`)** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) (`746ccdfbd3`) | Verifies `isaaclab3.0` task IDs (`G1/Go2/R1/H2/As2`), `deploy.yaml` joint/motor slot dimensions (`R1: 24/31`, `H2: 29/31`), and sibling `policy.onnx` + `policy.onnx.data` weights | [scripts/audit_isaaclab3_branch_and_deploy.py](scripts/audit_isaaclab3_branch_and_deploy.py) |
| **`.npz` Quaternion Order Auditor** | [`unitree_rl_lab#153`](https://github.com/unitreerobotics/unitree_rl_lab/pull/153) & [`#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Pure-stdlib `.npz`/`.npy` audit checking `quat_order == xyzw`, unit-norm tolerance, NaN/Inf, and mislabeled `wxyz` scalar columns | [scripts/audit_npz_quat_order.py](scripts/audit_npz_quat_order.py) |
| **ONNX Runtime & Eigen UB Scanner** | [`unitree_rl_lab#155`](https://github.com/unitreerobotics/unitree_rl_lab/pull/155) & [`#152`](https://github.com/unitreerobotics/unitree_rl_lab/pull/152) | Scans local clones for unversioned `libonnxruntime.so` CMake targets and `auto ...toRotationMatrix().transpose()` dangling Eigen UB | [scripts/preflight_onnxruntime_and_eigen.py](scripts/preflight_onnxruntime_and_eigen.py) |
| **Zero-Dependency Unit Test Suites** | Offline CI verification | **33 deterministic unit tests** (`15` Isaac Lab 3.0 + `18` SuperMimic H2X `9cbbefdbbd`/`e37cf27829`) passing with zero external packages | [test_isaaclab3_migrator.py](scripts/test_isaaclab3_migrator.py) · [test_supermimic_h2x_deploy.py](scripts/test_supermimic_h2x_deploy.py) |
| **G1 / R1 / H2 / As2 Migration Checklist** | [`unitree_rl_lab#156`](https://github.com/unitreerobotics/unitree_rl_lab/pull/156) | Per-model `PENDING` physical bench acceptance table covering transport, SDK tier, gantry/E-stop, and MuJoCo pre-flight gates | [docs/isaaclab3_migration_checklist.md](docs/isaaclab3_migration_checklist.md) |

### Quick Usage (Read-Only, Zero External Dependencies)

```bash
# 1. Run all 33 offline unit tests (15 Isaac Lab 3.0 + 18 SuperMimic H2X)
python3 -m unittest discover -s scripts -p "test_*.py" -v

# 2. Audit 9cbbefdbbd State_SuperMimic config.yaml (catches duplicate FSM.SuperMimic_common L120/L146)
python3 scripts/audit_supermimic_h2x_deploy.py --config-yaml deploy/robots/h2x/config/config.yaml

# 3. Audit 9cbbefdbbd config.yaml + ONNX metadata_props
python3 scripts/audit_supermimic_h2x_deploy.py --config-yaml deploy/robots/h2x/config/config.yaml --onnx policy_motion.onnx --require-onnx-metadata
```

```bash
# 4. Backward-compatible audit for legacy e37cf27829 deploy.yaml + Fortran-order .npz
python3 scripts/audit_supermimic_h2x_deploy.py --deploy-yaml params/deploy.yaml --npz params/synthetic_biped_gait_demo.npz

# 5. Audit unitree_rl_lab@isaaclab3.0 across all 5 robots (G1/Go2/R1/H2/As2)
python3 scripts/audit_isaaclab3_branch_and_deploy.py --repo-root /path/to/unitree_rl_lab --robots g1_29dof go2 r1 h2 as2
```

## 4. Companion Unitree Open-Source Repositories (9-Repo Cluster)

- **Awesome Unitree Master Index (40 EN Guides + 9 Open-Source Repos + GitHub Pages)**: [awesome-unitree-sdk2-ros2](https://github.com/guma-robots/awesome-unitree-robotics) · [GitHub Pages](https://guma-robots.github.io/)

- **Unitree SDK2 & CycloneDDS Doctor**: [unitree-sdk2-dds-doctor](https://github.com/guma-robots/unitree-cyclonedds-doctor)

- **Unitree URDF vs. MJCF Drift Auditor**: [unitree-urdf-mjcf-drift-auditor](https://github.com/guma-robots/unitree-sim2real-preflight-bench)

- **Unitree XR Teleop & `unitree_lerobot` Dataset Auditor (`v1.1.0`)**: [unitree-xr-teleop-dataset-auditor](https://github.com/guma-robots/humanoid-daq-audit)

- **Unitree R1-7a Hand-Eye Calibration (`v1.1.0`)**: [unitree-r1-7a-hand-eye-calibration](https://github.com/guma-robots/guma-unitree-devkit)

- **G1 / Go2 Starters & Onboarding Notes**: [unitree-g1-ros2-isaaclab-quickstart](https://github.com/guma-robots/guma-unitree-devkit) · [unitree-go2-edu-ros2-starter](https://github.com/guma-robots/unitree-cyclonedds-doctor) · [unitree-dev-onboarding-notes](https://guma-robots.github.io/)

## 5. Honest Engineering Boundaries

- **Offline Audit vs. Real-Robot Verification**: Passing `audit_supermimic_h2x_deploy.py`, `audit_isaaclab3_branch_and_deploy.py`, `audit_npz_quat_order.py`, and `preflight_onnxruntime_and_eigen.py` confirms offline file, contract, and source hygiene only. Physical deployment on Unitree G1 EDU, R1, H2/H2-X (25p9), or As2 EDU remains `PENDING` until `unitree_mujoco` DDS dry-run, overhead gantry, and hardware E-stop verification pass on site.

- **Platform Scope**: Consumer Unitree G1 AIR and Go2 AIR/PRO lack full low-level `unitree_sdk2` access; Unitree Go2 / Go2-W factory WebRTC stacks are excluded from remote SSH fleet automation; Unitree H2 / H2-X (25p9) SuperMimic evaluation targets full-size bipedal research rather than commercial H2 choreography or public dancing.

- **Simulation Pool & PoC Scope**: The simulation-screened MuJoCo Sim2Real v1.1 motion clips in **Motion Studio** are a simulation-screened pool rather than individually real-robot-tested clips; dual-arm autonomous manipulation remains scoped R&D/PoC under **DAQ Center**.

## 6. Releases, Engineering Guides & 1-on-1 Onboarding

- **Download Verified `v1.2.1` Release Assets (`9cbbefdbbd` `State_SuperMimic` + `isaaclab3.0` Auditors & 33/33 Unit-Test Output)**: <https://github.com/guma-robots/guma-unitree-devkit/releases>

- **Unitree H2 / H2X `unitree_rl_mjlab` & Sim-to-Real Research Guide**: <https://www.lllrobots.com/en/insights/unitree-h2-h2x-rl-mjlab-sim2real-research-guide.html?utm_source=github&utm_medium=readme&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Explore Motion Studio (1080P Choreography & Motion Library Console)**: <https://www.lllrobots.com/en/motion-studio.html?utm_source=github&utm_medium=readme_top&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Unitree Isaac Lab 3.0 Migration & ONNX Runtime Sim-to-Real Guide**: <https://www.lllrobots.com/en/insights/unitree-isaac-lab-3-0-migration-onnxruntime-sim2real-guide.html?utm_source=github&utm_medium=release_v1_2_1&utm_campaign=unitree-isaaclab3-sim2real-migrator>

- **Get an itemized Unitree complete-robot quote + 1-on-1 engineering onboarding**: <https://www.lllrobots.com/en/contact.html?source=h2-edu&utm_source=github&utm_medium=release_v1_2_1&utm_campaign=unitree-isaaclab3-sim2real-migrator#rfq-form>

- **WhatsApp Business (Direct Engineering Desk)**: [+86 199 0379 9558](https://wa.me/8619903799558)

## 7. License

All Python scripts and tests are licensed under the **MIT License** ([`LICENSE`](LICENSE)). Written documentation (`README.md` and `docs/`) is licensed under **CC BY 4.0** ([`LICENSE-DOCS.md`](LICENSE-DOCS.md)). Contains zero credentials, internal hosts, or customer data.

<!-- DUAL-BRAND-HUB:START -->
## Canonical GUMA Open-Source Hub & Dual-Brand Desk

- **GUMA Open-Source Organization & Docs**: [guma-robots](https://github.com/guma-robots) · [Developer Hub](https://guma-robots.github.io/) · [Sim2Real Preflight Bench (HF)](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench)
- **Zero-Login Online Workbenches**: [Robots Studio](https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=github_readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) · [Motion Studio](https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=github_readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) · [DAQ Center](https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=github_readme&utm_campaign=unitree-isaaclab3-sim2real-migrator)
- **New Hardware Procurement & Export (Shanghai GUMA Robotics Co., Ltd. · 400-160-6010)**: [Unitree R1/G1/Go2 Specs & Quote](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=github_readme&utm_campaign=unitree-isaaclab3-sim2real-migrator) · [GoomRobot Export Portal](https://goomrobot.com/?utm_source=github&utm_medium=github_readme&utm_campaign=unitree-isaaclab3-sim2real-migrator)
- **48-Point Pre-Owned Robot Inspection & Valuation (JiFuBao / Guangzhou Xiawa Technology Co., Ltd. · 400-110-1606)**: [48-Point Video Inspection Guide](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=github_readme&utm_campaign=unitree-isaaclab3-sim2real-migrator)
<!-- DUAL-BRAND-HUB:END -->
