## v0.4 — PD Gain & Target Tuning
- **Change:** Reduced PD gains from `kp_sh=80, kd_sh=12, kp_el=50, kd_el=8` to `kp_sh=18, kd_sh=6, kp_el=10, kd_el=3`, and adjusted target angles from `(135°, 20°)` to `(120°, 15°)`.
- **Why:** Initial high stiffness caused excessive angular acceleration and overshoot on the lightweight upper-limb model.
- **Result:** Eliminated violent overshoot; arm lifted smoothly to a shot apex at `simTime = 0.92 s` (`shoulderElv = 90.33°`, `elbowFlex = 17.21°`, `handY = +0.0106 m`, up from `-0.4658 m`). Exported updated `shot_motion.sto` and `shot_telemetry.png`.