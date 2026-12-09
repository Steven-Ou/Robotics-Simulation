Markdown
## How to Run

### 1. Run the Simulation & `kdb+/q` Telemetry Pipeline
Make sure `opensim_env` is active and your `kc.lic` file is placed in the project root (or `QLIC` is set), then run:

```bash
python stream_shot.py
This executes all 4 PD controller profiles (midrange_swish, three_pt_swish, underdamped_miss, and overdamped_miss), streams 880 frames into kdb+, prints the benchmark and shot outcome tables, and generates:

ue_basketball_midrange.osim and shot_midrange.sto (4.20 m mid-range swish)

ue_basketball_3pt.osim and shot_3pt.sto (6.75 m 3-pointer swish)

shot_telemetry.png (3-panel telemetry dashboard)

(Optional) To start the standalone kdb+ RDB listener:

Bash
q rdb.q -p 5000
2. Play Back the 3D Animations in OpenSim Creator
Open OpenSim Creator.

Mid-Range Swish (4.20 m):

Go to File → Open and select ue_basketball_midrange.osim.

Go to File → Load Motion and select shot_midrange.sto.

Press Play on the timeline bar.

3-Pointer Swish (6.75 m):

Go to File → Open and select ue_basketball_3pt.osim.

Go to File → Load Motion and select shot_3pt.sto.

Press Play on the timeline bar.