## v0.8.1 — Virtual Shot Impulse Calibration
- **Change:** Lowered `impulse_scale` in `stream_shot.py` from `2.2` to `1.55`.
- **Why:** At `2.2`, the tuned shot peaked at `5.89 m` and overshot the `3.05 m` regulation rim (`MISS`).
- **Result:** Pending re-run to verify `tuned` shot registers `MAKE` in the `shots` kdb+ table and `shot_telemetry.png`.