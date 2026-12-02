# Sadong ROV — Gazebo underwater inspection simulator

[한국어 사용 설명서](README_KO.md) · [GitHub 업로드 안내](GITHUB_UPLOAD_KO.md) · [실험 방법](docs/EXPERIMENTS.md)

Ulleungdo Sadong Port trial environment for an **experimental underwater ROV** using **Gazebo Sim Jetty 10.5.0**, Python controllers, GIS-derived seabed mesh, buoyancy, hydrodynamic drag, six thrusters, waypoint navigation, and a restricted **Ridge-regression AI assist** mode.

> **Research prototype, not a certified field inspection system.** Bathymetry, current values, vehicle parameters, and control gains are trial inputs; absolute geographic alignment and vertical datum are not yet validated. The current sea conditions are synthetic, not measured at Sadong Port.

## Status (December 2026)

| Capability | Current status |
| --- | --- |
| QGIS seabed OBJ | Gazebo visualization and basic collision tests passed |
| WASD spectator camera | Tested on Windows |
| Buoyancy and hydrodynamic damping | Initial physical behavior tested |
| Six thrusters + attitude/depth PID | Forward motion and hold mode tested |
| Zigzag waypoint navigation | v0.6.0 and 0.2 m/s current (v0.6.1.1) completed |
| 0.5 m/s current | Previous versions failed WP01; later modifications need independent validation |
| AI Shadow (v0.6.2) | Short-horizon Y-displacement prediction evaluated; limited data |
| AI Assist (v0.6.3) | **Implementation prepared; A/B operating improvement not yet verified** |

## Requirements

- Windows with [Miniforge](https://github.com/conda-forge/miniforge) and Conda environment named `gz-env`
- Gazebo Sim Jetty 10.5.0 and the matching Python bindings (`gz-sim`, `gz-sim-python`, `gz-msgs` etc.), previously installed in `gz-env`
- PowerShell; the project `.ps1` scripts use paths relative to their own location
- Existing `gz-env` is assumed: **this repository is not a fully reproducible environment installer**

## Quick start (Windows PowerShell)

Run each command in **a separate PowerShell** and keep the Gazebo server running. Start from the extracted / cloned repository root:

```powershell
# A: current case c05 server
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\01_run_case_server.ps1" -Case c05
```

```powershell
# B: Gazebo GUI
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\02_run_gui.ps1"
```

Press **Play** in Gazebo. Then choose **only one** control mode in PowerShell C:

```powershell
# Baseline (AI calculates predictions but does not alter thrusters)
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\10_run_baseline_v063.ps1" -Case c05

# OR, after stopping and resetting the server, AI-assisted run
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\11_run_ai_assist_v063.ps1" -Case c05
```

After running both experiments **from fresh Gazebo server states**:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File ".\12_compare_v063.ps1" -Case c05
```

Outputs appear in `logs/` and `reports/`; both output directories are ignored by Git. Do not run two thruster controllers concurrently. For detailed operation and error codes, see [README_KO.md](README_KO.md).

## Project layout

```text
sadong-rov-gazebo/
├─ worlds/               Gazebo SDF worlds for c00, c02 and c05
├─ models/               Seabed geometry and model definitions
├─ gui/                  Spectator / close-up camera presets
├─ reference_logs/       c02/c05 synthetic-trial logs for AI retraining
├─ ai_shadow_model_v062.json     Pretrained experimental Ridge coefficients
├─ rov_ai_assist_waypoint_v063.py    Restricted AI/PID waypoint controller
├─ nav_guidance_v0613.py          Current-compensated guidance
├─ train_ai_shadow_v062.py        Script to retrain the Ridge model
├─ *.ps1                 Windows scripts to launch and compare trials
├─ logs/                 Local run output (ignored by Git)
└─ reports/              Local evaluation output (ignored by Git)
```

## Data / publishing note

`reference_logs/` contains simulation route data, not measured sea-state data. Public redistribution permission for source bathymetry / associated map-derived content has **not** been independently confirmed. Review the source data's applicable terms before publishing the seabed asset publicly. Start with a **private** GitHub repository. Check all files for keys or private paths before every public release.

No open-source license has been chosen. A license can be added later when the project owner decides what reuse rights to grant.
