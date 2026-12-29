# Rail Tunnel Linescan Sim

<p align="center">
  <a href="README.md">简体中文</a> | <strong>English</strong>
</p>

<p align="center">
  <a href="https://github.com/chubbyk-uu/rail-tunnel-linescan-sim/actions/workflows/ci.yml"><img src="https://github.com/chubbyk-uu/rail-tunnel-linescan-sim/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg" alt="ROS 2 Jazzy"></a>
  <a href="https://gazebosim.org/docs/harmonic/"><img src="https://img.shields.io/badge/Gazebo-Harmonic-F58113.svg" alt="Gazebo Harmonic"></a>
  <a href="docs/DEPLOYMENT.md"><img src="https://img.shields.io/badge/CUDA%2012.8%20%7C%20OptiX-9.1-76B900.svg" alt="CUDA 12.8 | OptiX 9.1"></a>
</p>

A high-fidelity end-to-end simulation and reconstruction platform for a rail-mounted subway tunnel inspection robot. An ~120 kg rail vehicle travels along steel rails while a coaxially rotating 4096-pixel line-scan camera and COB strip light perform encoder-triggered helical scanning. **Gazebo Harmonic** simulates wheel–rail contact dynamics, **NVIDIA OptiX** accelerates GPU line-scan ray tracing, and **ROS 2 Jazzy / RViz** provides mission control. Captured raw scans go through calibration correction, unrolling, feature matching, and global optimization to reconstruct multi-gigapixel lining maps for both **20 m straight** and **40 m S-curve** tunnels.

> **Strict Ground-Truth Isolation**: The production reconstruction pipeline consumes only raw images, public encoder/gating records, nominal configs, and target-estimated calibrations. Simulation poses, true wheel diameters, mounting errors, ground-truth meshes, and defect locations are strictly isolated for data generation and independent evaluation.

---

## Visual Overview

| Gazebo Wheel–Rail Motion & Rotary Scanning | RViz Mission Control & Live Capture Preview |
| :---: | :---: |
| ![Gazebo rotary tunnel scan](docs/media/gazebo_scan.gif)<br>[High-resolution static PNG](docs/media/gazebo.png) | ![RViz capture and mission control](docs/media/rviz_capture.gif)<br>[High-resolution static PNG](docs/media/rviz.png) |

> [!NOTE]
> These animations are generated from real mission recordings to illustrate the UI and rotary mechanism. They use an earlier lighting setup and do not serve as image-quality or performance evidence for the current gain-2.4 baseline — see [Media Sources & Hashes](docs/media/README.md).

---

## Reconstruction Results

Both comparison panels share the same layout: the left column places raw helical strips at fixed per-revolution offsets (preserving helical slant), and the right column shows the calibrated, unrolled, and globally optimized unblended mosaic (seam blending is disabled by default). Each panel presents an **8–11 m top-60°** overview followed by **1:1 native-scale crops (0.2 mm/px)** of ring joints and fine cracks. Horizontal axis: chainage along the tunnel centerline; vertical axis: cross-sectional arc length.

### 20 m Straight Tunnel (Combined-Error Scenario)

![Raw helical strips vs. optimized mosaic for 20 m straight tunnel with joint and crack crops](docs/media/reconstruction_comparison.png)

Captured from the 20 m straight combined-error acceptance run (simultaneous wheel-diameter bias, scan-axis mounting error, track undulation, and assumed sensor noise). [Image provenance](docs/media/README.md#20米里程碑对比2026-10-05)

### 40 m S-Curve Tunnel (Nominal Curved Alignment)

![Raw helical strips vs. optimized mosaic for 40 m S-curve tunnel with joint and crack crops](docs/media/s_curve_40m_comparison.png)

Captured from the left-bend section of the 40 m S-curve (30 m minimum centerline radius; full output covers 0–40 m × top 240°). [Full 40 m S-curve overview](docs/media/s_curve_40m_mosaic.png) · [Image provenance](docs/media/README.md#40-米-s-弯拼接2026-12-02)

---

## Acceptance Summary

| Scenario | In-Window / Inter-Window Seam P95 | Full Map Scale & Coverage | Key Runtime Metrics |
| :--- | :---: | :---: | :--- |
| [20 m Straight Combined Error](docs/MILESTONE_20M.md) | **0.515 / 0.587 px** | **5.76 gigapixels**, zero holes | Combined wheel, mount, track undulation & noise |
| [40 m S-Curve Nominal](docs/MILESTONE_S_CURVE_40M.md) | **0.325 / 0.345 px** | **11.52 gigapixels**, zero holes | Full mosaic in **14 min 09 s**; textured GUI capture RTF **0.978**, median preview **30 FPS** |

- The 20 m straight combined-error scenario enables wheel-diameter bias, scan-axis mounting error, track undulation, and assumed noise simultaneously. The 40 m S-curve uses nominal curved rails, paired calibration, an independent crack seed, and dual measuring wheels to estimate vehicle heading.
- Full evaluation criteria and reproduction steps: [Evaluation Protocol](docs/EVALUATION.md) · [40 m Frozen Acceptance Reproduction](docs/STAGE_D.md#40-米冻结验收复现).

---

## Key Features

- **Wheel–Rail Contact Dynamics & Continuous Rotary Scanning**: An ~120 kg front-driven rail bogie with dual 80 mm measuring wheels interacts with undulating rails in Gazebo, naturally inducing realistic vehicle roll, pitch, and heave.
- **Causal Encoder Timing & GPU OptiX Line-Scan Imaging**: Quantized shaft-angle edges pass through causal frequency multiplication/division and angular gating (~28.444 kHz line rate). NVIDIA OptiX traces each exposure against detailed tunnel segments, mortar joints, and 0.2–0.6 mm cracks with bounded buffering and sequential chunk storage.
- **Multi-Gigapixel Straight & Curved Reconstruction (D1–D3)**: Combines target-estimated dark/flat-field and distortion calibration, CUDA unrolling and inverse resampling, image correspondence matching, and joint continuous trajectory + shared radial depth optimization to produce unblended 0.2 mm/px maps with coverage and provenance masks.
- **Reproducible Error Scenarios & Truth-Isolation Auditing**: Supports configurable wheel-diameter, mounting, undulation, and noise combinations alongside public-input whitelist auditing and independent true-mesh evaluation.

---

## System Architecture

```mermaid
flowchart LR
  subgraph Sim["Online Simulation & Capture Generation (Private Truth)"]
    direction TB
    Cfg["Scene Config & Private Truth<br/>Alignment / Mesh / Defects / Optical Key"]
    Gz["ssb_gazebo<br/>Wheel-Rail Dynamics / Contact / GUI"]
    Core["ssb_core<br/>Encoder Timing / OptiX Imaging / Storage"]
    Rviz["ssb_rviz<br/>Mission Control Panel / Live Preview"]

    Cfg --> Gz & Core
    Gz --> Core
    Rviz <--> Core
  end

  Pub[("Public Capture Session<br/>Raw Scans / Encoders / Gate / Nominal Config")]

  subgraph Recon["Offline Production Reconstruction (No Truth Access)"]
    direction LR
    D1["D1 Calibrate & Unroll"]
    D2["D2 Image Matching"]
    D3["D3 Trajectory & Depth Optimization"]
    Out[("Unblended 0.2 mm/px Mosaic<br/>Coverage & Source Masks")]

    D1 --> D2 --> D3 --> Out
  end

  Eval["Isolated Ground-Truth Evaluation<br/>Seam P95 / Drift / Coverage Audit"]

  Core --> Pub --> D1
  Out --> Eval
  Cfg -.evaluation only.-> Eval
```

| Package | Responsibility |
| :--- | :--- |
| `src/ssb_core` | C++ / CUDA / OptiX core: causal encoder timing, OptiX line-scan renderer, chunked session storage, and hash provenance |
| `src/ssb_gazebo` | Gazebo rail-vehicle dynamics world, wheel–rail contact, system plugin, and scanning-light GUI |
| `src/ssb_rviz` | RViz tunnel scene display and **Tunnel Scan Mission** control & low-rate preview panel |
| `src/ssb_tools` | Python asset generation, target calibration, D1–D3 reconstruction pipeline (CUDA/CPU), and isolated evaluation suite |

> Generated asset bundles, raw capture sessions, build outputs, and logs stay under `local_data/`, `sessions/`, `build/`, and `log/` and are never committed to Git.

---

## Scanning Specifications

| Item | Current Baseline |
| :--- | :--- |
| Tunnel & Output Grid | 2.75 m inner radius; 20 m straight (57,596 × 100,000 px) / 40 m S-curve (57,596 × 200,000 px); top 240° at 0.2 mm/px |
| Camera & Angular Gating | Mono8, 4096 px, 7.04 µm pitch, 90 mm lens; starts downward, scans −125° to +125° (250°), outputs −120° to +120° |
| Motion & Line Trigger | 0.2 m/s nominal, **encoder-estimated** 0.6 m/rev; 2500 PPR, AB 4× quadrature, ×128 ÷ 15 (~28.444 kHz nominal) |
| Optics & Lining Surface | Response gain 2.4, 8 µs exposure, +0.6% assumed distortion; Concrete034, mortar joints, and multi-scale cracks |
| Default Demo Setup | 80/80 mm measuring wheels, nominal mount, 2 mm track undulation; sensor noise & seam blending off by default ([Error Scenarios](docs/ERROR_SCENARIOS.md)) |

---

## Installation & Quick Start

### Environment Baseline

- **Common stack**: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, CUDA Toolkit 12.8, OptiX SDK 9.1.0, system Python 3.12.

| Platform | Deployment Guide |
| :--- | :--- |
| **WSL2 / WSLg** | [WSL Deployment](docs/deployment/WSL.md): Windows NVIDIA driver, isolated OptiX runtime, patched private Mesa; keep repo & data on the Linux filesystem |
| **Native Ubuntu** | [Native Linux Deployment](docs/deployment/LINUX.md): system NVIDIA / OpenGL / OptiX without WSL components |

> [!IMPORTANT]
> Full acceptance was completed on **WSL2 / RTX 5080**; full end-to-end native Linux acceptance on a separate host has not yet been performed. Follow [Common Deployment](docs/DEPLOYMENT.md) first to install dependencies, build, and pass the real OptiX ray probe before generating scene assets.

### Fetch Assets & Launch a Mission

Public CC0 PBR source textures ([Concrete034](https://ambientcg.com/view?id=Concrete034), etc.) are downloaded with SHA-256 verification and compiled locally into the default 20 m demo bundle (the generator refuses to overwrite existing directories; skip steps 1–2 if your demo bundle already exists):

```bash
# Run from the repository root after sourcing /opt/ros/jazzy/setup.bash and install/setup.bash
# 1. Download and verify public PBR source textures (respects shell proxy settings)
python3 tools/download_demo_sources.py --output local_data/stage_b/sources \
  > /tmp/ssb_download.log 2>&1

# 2. Build the default 20 m demo bundle from sources (use --runtime native on native Linux)
python3 tools/build_demo_from_sources.py --runtime wsl \
  --sources local_data/stage_b/sources --work local_data/stage_b/build_NEW \
  --output local_data/stage_b/contact_demo_buffered > /tmp/ssb_assets.log 2>&1

# 3. Launch Gazebo + RViz (click Start in the RViz panel to begin capture)
tools/run_mission.sh --gz-gui > /tmp/ssb_mission.log 2>&1
```

- **Mission modes**: In RViz, **Wall coverage** specifies the target wall start and length (minimum 1 m, with Start / Pause / Resume / Stop) and initializes the vehicle at the derived overscan start position. **Vehicle travel** specifies estimated vehicle travel distance only and does not guarantee full-angle wall coverage over the same span.
- Capture stores raw Mono8 scans; distortion and flat-field corrections run offline prior to mosaicking. Rebuild cleanly after any commit or source change (including doc commits) before formal capture so build provenance stays valid.
- Headless capture, D1–D3 reconstruction, viewer commands, and manual asset downloads: [Quickstart](docs/QUICKSTART.md) · [Assets Guide](docs/ASSETS.md).

---

## Testing & Verification

```bash
# Full GPU test suite (pre-merge gate on GPU host: includes OptiX & CUDA, zero skips)
python3 tools/run_tests.py > /tmp/ssb_test.log 2>&1

# Lint changed lines on the current branch (ruff + clang-format)
python3 tools/lint_changed.py
```

- GitHub Actions CI ([.github/workflows/ci.yml](.github/workflows/ci.yml)) runs a CPU-only build (`-DSSB_IMAGING=OFF`) with `--profile cpu-ci`; passing CI does not substitute for the local GPU OptiX/CUDA/Gazebo/RViz suite.
- Regular automated tests synthesize compact fixtures in temporary directories. Full-scale capture, independent re-imaging, and geometric acceptance scripts live under [Integration Tools](tools/integration/README.md).

---

## Documentation

> Note: Detailed technical guides under `docs/` and `DESIGN.md` are currently maintained in Simplified Chinese.

| Entry Point | Contents |
| :--- | :--- |
| [Docs Index](docs/README.md) / [System Design](DESIGN.md) | Current scope, truth boundaries, chaptered design, and stage guides |
| [Deployment](docs/DEPLOYMENT.md) / [Quickstart](docs/QUICKSTART.md) / [Assets](docs/ASSETS.md) | Dependencies, OptiX self-check, asset generation, headless capture & reconstruction |
| [20 m Straight](docs/MILESTONE_20M.md) / [40 m S-Curve](docs/MILESTONE_S_CURVE_40M.md) / [Evaluation](docs/EVALUATION.md) | Measured acceptance results, sampling rules, truth isolation & evidence boundaries |
| [Error Scenarios](docs/ERROR_SCENARIOS.md) / [Stage D](docs/STAGE_D.md) / [Performance](docs/D3_PERFORMANCE.md) | Error injection/reproduction, 40 m frozen S-curve commands, and stage timing |
| [Roadmap](docs/ROADMAP.md) / [Data Retention](docs/DATA_RETENTION.md) | 50 m scaling plan, local large-data retention, and safe cleanup rules |
| [Development Rules](docs/DEVELOPMENT_RULES.md) / [History Archive](docs/history/README.md) | Provenance chain, WSL I/O constraints, and historical failure postmortems |

---

## License

The source code and generated assets distributed in this repository (`assets/cracks/generated/`) are licensed under the **GNU General Public License v3.0 or later (GPL-3.0-or-later)** — see [LICENSE](LICENSE) for full terms.

> Note: External PBR source textures downloaded locally for demo generation (ambientCG `Concrete034`, Poly Haven `Painted Plaster Wall` and `Grey Plaster`) are licensed under **CC0** by their respective authors and are not redistributed in this repository.
