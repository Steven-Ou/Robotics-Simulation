# 🏀 Robotic Basketball Shot Simulation & Real-Time Telemetry

> Closed-loop **OpenSim 4.5** (`MoBL_ARMS`) upper-limb shooting physics streamed at **100 Hz** into **kdb+/q (PyKX / KDB-X)** for multi-shot PD control benchmarking and 3D court playback.

![Python](https://img.shields.io/badge/Python-3.9-3776AB?logo=python&logoColor=white)
![OpenSim](https://img.shields.io/badge/OpenSim-4.5-1E293B)
![kdb+/q](https://img.shields.io/badge/kdb+%2Fq-PyKX-EA580C)
![Platform](https://img.shields.io/badge/Platform-macOS%20Apple%20Silicon-0F172A)

---

## Overview & Key Profiles

| Profile | Distance | Shoulder PD (`Kp / Kd`) | Target (`Sh / El`) | Outcome |
| :--- | :---: | :---: | :---: | :---: |
| `midrange_swish` | `4.20 m` | `35.0 / 8.0` | `132° / 12°` | **MAKE** |
| `three_pt_swish` | `6.75 m` | `48.0 / 7.5` | `140° / 8°` | **MAKE** |
| `underdamped_miss` | `4.20 m` | `60.0 / 2.5` | `135° / 10°` | **MISS** (Long) |
| `overdamped_miss` | `4.20 m` | `18.0 / 14.0` | `130° / 15°` | **MISS** (Short) |

---

## Tech Stack

* **Biomechanics & 3D:** OpenSim 4.5 (`opensim`, Simbody), MoBL-ARMS (`ue_torque.osim`), OpenSim Creator
* **Time-Series Telemetry:** KDB-X Community Edition, `pykx`, `rdb.q`
* **Analytics & Tooling:** Python 3.9, `numpy`, `matplotlib`, `python-pptx`, VS Code, Repomix

---

## How to Run

### 1. Prerequisites & KDB-X License (`kc.lic`)
1. Activate your `opensim_env` Conda environment (`Python 3.9` with `opensim`, `pykx`, `numpy`, and `matplotlib`).
2. **Get a free `kc.lic` license:** Because `kc.lic` is a personal license file, it is excluded from this repository via `.gitignore`. To run the Python/kdb+ pipeline locally:
   * Download a free **KDB-X Community Edition** license (`kc.lic`) from [KX](https://kx.com/).
   * Place `kc.lic` in the project root directory (or export `QLIC=$(pwd)`).
   * *(Note: No license is needed if you only want to view the pre-generated `.osim` and `.sto` animations in OpenSim Creator.)*

### 2. Run the Simulation & `kdb+/q` Pipeline
```bash
python stream_shot.py
```

This runs all 4 PD profiles, logs 880 frames into `kdb+`, prints the benchmark and shot verdict tables, and generates:
* `ue_basketball_midrange.osim` + `shot_midrange.sto` (`4.20 m` mid-range swish)
* `ue_basketball_3pt.osim` + `shot_3pt.sto` (`6.75 m` 3-pointer swish)
* `shot_telemetry.png` (3-panel telemetry dashboard)

Optional standalone `kdb+` RDB listener:

```bash
q rdb.q -p 5000
```

### 2. View 3D Animations in OpenSim Creator
* **Mid-Range Swish (`4.20 m`):** **File → Open** `ue_basketball_midrange.osim` → **File → Load Motion** `shot_midrange.sto` → **Play**.
* **3-Pointer Swish (`6.75 m`):** **File → Open** `ue_basketball_3pt.osim` → **File → Load Motion** `shot_3pt.sto` → **Play**.

> [!TIP]
> Always use **File → Load Motion** to play back `.sto` trajectories. Avoid clicking the green **Simulate** button on the toolbar, which runs unactuated gravity-only physics and drops the ball through the court.