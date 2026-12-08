## v0.6 – v0.8 — Full Upgrade: Wrist Flick, Virtual Basketball Arc & Multi-Shot kdb+ Benchmark
- **Change:**
  - **Wrist Flick (`v0.8`):** Added auto-detected `wrist_flex` PD actuator that holds `-30°` in the pocket and snaps to `+45°` at `t = 0.55 s` for follow-through.
  - **Virtual Basketball Projectile (`v0.6`):** Extracted 3D hand linear velocity via `getLinearVelocityInGround(state)` at peak release speed, simulated parabolic flight toward a `3.05 m` regulation hoop, and logged release speed, launch angle, peak arc height, and `MAKE`/`MISS` verdict into a new `shots` kdb+ table.
  - **Multi-Shot Benchmark (`v0.7`):** Added a `shotId` symbol column and ran 3 PD profiles (`underdamped`, `tuned`, `overdamped`) totaling 450 frames in `kdb+`, aggregated via a `q` `select ... by shotId` query, and upgraded `shot_telemetry.png` to a 3-panel dashboard.
- **Why:** Demonstrates real-time multi-run time-series aggregation in `kdb+/q`, connects upper-limb biomechanics directly to basketball shot outcomes, and adds realistic wrist follow-through.
- **Result:** Pending execution and verification.