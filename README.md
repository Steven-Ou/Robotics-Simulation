# Robotic Basketball Shot Simulation & Telemetry Pipeline

An end-to-end closed-loop biomechanical basketball shot simulation built in **OpenSim 4.5** (`MoBL_ARMS`) and **Python 3.9**, streaming 100 Hz joint kinematics and torques into an embedded **kdb+/q (PyKX / KDB-X)** time-series engine for multi-shot PD benchmarking and 3D court visualization.

---

## Tech Stack & Libraries
* **Physics & Biomechanics:** OpenSim 4.5 (`opensim`, Simbody multibody solver), MoBL-ARMS Upper Extremity Torque Model (`ue_torque.osim`, Saul et al., 2015)
* **Telemetry Database:** KDB-X Community Edition, `pykx` (in-process kdb+/q engine), `rdb.q`
* **Data Processing & Visualization:** `numpy`, `matplotlib`, `python-pptx`, OpenSim Creator
* **Development & AI Tooling:** Python 3.9 (Conda), VS Code, Gemini, Repomix (`npx repomix`)

---

## Repository Structure
* `stream_shot.py` — Main simulation pipeline: runs 4 PD controller profiles, streams 880 kinematic frames into `kdb+`, solves swish ballistics, exports 3D court models (`.osim`) and trajectories (`.sto`), and renders `shot_telemetry.png`.
* `rdb.q` — Standalone `kdb+/q` real-time database schema (`port 5000`).
* `ue_torque.osim` — Base MoBL-ARMS upper-limb torque model.
* `ue_basketball_midrange.osim` & `shot_midrange.sto` — Generated 3D court, full-body shooter, and `4.20 m` mid-range swish animation.
* `ue_basketball_3pt.osim` & `shot_3pt.sto` — Generated 3D court, full-body shooter, and `6.75 m` 3-pointer swish animation.
* `shot_telemetry.png` — 3-panel dashboard (Mid-Range vs. 3-Pointer joint angles, hand release speed profiles, and basketball flight arcs).
* `CHANGELOG.md` — Version history (`v0.1` through `v2.2.1`).

---

## Prerequisites & Setup

1. **Create and activate the Conda environment (macOS Apple Silicon):**
   ```bash
   conda create -n opensim_env python=3.9 -y
   conda activate opensim_env