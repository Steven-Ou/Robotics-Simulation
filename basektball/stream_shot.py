import opensim as osim
import pykx as kx
import math
import matplotlib.pyplot as plt

MODEL_PATH = "ue_torque.osim"
HAND_BODY = "hand"

# Regulation basketball constants (meters, m/s^2)
G = 9.81
SHOULDER_HEIGHT_OFFSET = 1.55  # Offsets model ground origin to standing shoulder height
HOOP_HEIGHT = 3.05  # Regulation 10 ft rim
HOOP_DIST = 2.60  # Close mid-range so arm + hoop fit cleanly in 3D view
IMPULSE_SCALE = 2.0  # Calibrated so 'tuned' swishes at 2.60m

# 1. Initialize in-memory kdb+ tables
kx.q("""
  kinematics:([] 
    shotId:`symbol$();
    simTime:`float$();
    shoulderElv:`float$(); 
    elbowFlex:`float$(); 
    wristFlex:`float$();
    shoulderTorque:`float$();
    elbowTorque:`float$();
    handY:`float$();
    handSpeed:`float$()
  );
  shots:([]
    shotId:`symbol$();
    releaseTime:`float$();
    releaseSpeed:`float$();
    launchAngle:`float$();
    peakArcHeight:`float$();
    distAtRim:`float$();
    verdict:`symbol$()
  )
""")

PROFILES = [
    {"id": "underdamped", "kp_sh": 55.0, "kd_sh": 3.0, "kp_el": 30.0, "kd_el": 1.5},
    {"id": "tuned", "kp_sh": 35.0, "kd_sh": 8.0, "kp_el": 20.0, "kd_el": 3.5},
    {"id": "overdamped", "kp_sh": 20.0, "kd_sh": 14.0, "kp_el": 12.0, "kd_el": 8.0},
]


def build_3d_scene_and_motion(tuned_states_table, hand_traj, release_info):
    """Creates ue_basketball.osim with a 3D ball + hoop and writes a swish shot_motion.sto."""
    t_rel, rx, ry, rz, vx, vy, vz = release_info
    v_horiz_raw = max(math.hypot(vx, vz), 1e-6)
    ux, uz = vx / v_horiz_raw, vz / v_horiz_raw
    v_h = max(v_horiz_raw * IMPULSE_SCALE, 0.5)
    v_y = vy * IMPULSE_SCALE

    hoop_x = rx + ux * HOOP_DIST
    hoop_y = HOOP_HEIGHT - SHOULDER_HEIGHT_OFFSET
    hoop_z = rz + uz * HOOP_DIST
    yaw = math.atan2(-uz, ux)  # Face backboard directly toward the shooter

    scene = osim.Model(MODEL_PATH)

    # 1. 3D Orange Basketball
    ball_body = osim.Body("basketball", 0.62, osim.Vec3(0), osim.Inertia(0.005))
    ball_geom = osim.Sphere(0.12)
    ball_geom.setColor(osim.Vec3(0.95, 0.42, 0.08))
    ball_body.attachGeometry(ball_geom)
    ball_joint = osim.FreeJoint(
        "ball_joint",
        scene.getGround(),
        osim.Vec3(0),
        osim.Vec3(0),
        ball_body,
        osim.Vec3(0),
        osim.Vec3(0),
    )
    scene.addBody(ball_body)
    scene.addJoint(ball_joint)

    # 2. 3D Rim, Backboard (rotated to face arm), and Pole
    rot_y = osim.Rotation(yaw, osim.CoordinateAxis(1))
    rim_frame = osim.PhysicalOffsetFrame(
        "rim_frame",
        scene.getGround(),
        osim.Transform(osim.Vec3(hoop_x, hoop_y, hoop_z)),
    )
    rim = osim.Cylinder(0.23, 0.025)
    rim.setColor(osim.Vec3(1.0, 0.25, 0.0))
    rim_frame.attachGeometry(rim)
    scene.addComponent(rim_frame)

    board_pos = osim.Vec3(hoop_x + ux * 0.28, hoop_y + 0.35, hoop_z + uz * 0.28)
    board_frame = osim.PhysicalOffsetFrame(
        "board_frame", scene.getGround(), osim.Transform(rot_y, board_pos)
    )
    board = osim.Brick(osim.Vec3(0.03, 0.50, 0.85))
    board.setColor(osim.Vec3(0.95, 0.95, 0.95))
    board_frame.attachGeometry(board)
    scene.addComponent(board_frame)

    pole_pos = osim.Vec3(
        hoop_x + ux * 0.38, (hoop_y - SHOULDER_HEIGHT_OFFSET) / 2.0, hoop_z + uz * 0.38
    )
    pole_frame = osim.PhysicalOffsetFrame(
        "pole_frame", scene.getGround(), osim.Transform(pole_pos)
    )
    pole = osim.Cylinder(0.05, (hoop_y + SHOULDER_HEIGHT_OFFSET) / 2.0)
    pole.setColor(osim.Vec3(0.35, 0.35, 0.40))
    pole_frame.attachGeometry(pole)
    scene.addComponent(pole_frame)

    scene.finalizeConnections()
    scene.printToXML("ue_basketball.osim")

    # 3. Build ball trajectory: follows hand before t_rel, then arcs cleanly into the rim
    times = tuned_states_table.getIndependentColumn()
    n = len(times)
    bx, by, bz = osim.Vector(n, 0.0), osim.Vector(n, 0.0), osim.Vector(n, 0.0)
    zeros = osim.Vector(n, 0.0)

    for idx, t in enumerate(times):
        if t <= t_rel:
            closest = min(hand_traj, key=lambda p: abs(p[0] - t))
            bx[idx], by[idx], bz[idx] = closest[1], closest[2], closest[3]
        else:
            dt_fly = t - t_rel
            bx[idx] = rx + ux * v_h * dt_fly
            by[idx] = max(
                ry + v_y * dt_fly - 0.5 * G * (dt_fly**2), -SHOULDER_HEIGHT_OFFSET
            )
            bz[idx] = rz + uz * v_h * dt_fly

    for col_name, vec in [
        ("/jointset/ball_joint/ball_joint_coord_0/value", zeros),
        ("/jointset/ball_joint/ball_joint_coord_1/value", zeros),
        ("/jointset/ball_joint/ball_joint_coord_2/value", zeros),
        ("/jointset/ball_joint/ball_joint_coord_3/value", bx),
        ("/jointset/ball_joint/ball_joint_coord_4/value", by),
        ("/jointset/ball_joint/ball_joint_coord_5/value", bz),
    ]:
        tuned_states_table.appendColumn(col_name, vec)

    osim.STOFileAdapter.write(tuned_states_table, "shot_motion.sto")
    print("Saved 3D swish scene: ue_basketball.osim + shot_motion.sto")


def run_shot(profile):
    shot_id = profile["id"]
    model = osim.Model(MODEL_PATH)
    actuators = model.getActuators()

    sh_act, el_act, wr_act = None, None, None
    for i in range(actuators.getSize()):
        act = actuators.get(i)
        name = act.getName().lower()
        if "shoulder_elv" in name:
            sh_act = osim.ScalarActuator.safeDownCast(act)
        elif "elbow_flexion" in name:
            el_act = osim.ScalarActuator.safeDownCast(act)
        elif "wrist_flex" in name or ("flexion" in name and "elbow" not in name):
            wr_act = osim.ScalarActuator.safeDownCast(act)

    state = model.initSystem()
    sh_act.overrideActuation(state, True)
    el_act.overrideActuation(state, True)
    if wr_act:
        wr_act.overrideActuation(state, True)

    coords = model.getCoordinateSet()
    sh_coord = coords.get("shoulder_elv")
    el_coord = coords.get("elbow_flexion")
    wr_coord = coords.get("wrist_flex") if coords.contains("wrist_flex") else None

    sh_coord.setValue(state, math.radians(45.0))
    el_coord.setValue(state, math.radians(105.0))
    if wr_coord:
        wr_coord.setValue(state, math.radians(-30.0))

    manager = osim.Manager(model)
    manager.initialize(state)

    dt = 0.01  # 100 Hz
    steps = 200  # 2.0 seconds so ball completes its arc through the hoop
    hand_body = model.getBodySet().get(HAND_BODY)

    best_speed = -1.0
    release_data = None
    release_3d = None
    hand_traj = []

    for i in range(1, steps + 1):
        t = i * dt
        if t < 0.35:
            sh_target, el_target, wr_target = (
                math.radians(55.0),
                math.radians(105.0),
                math.radians(-30.0),
            )
        else:
            sh_target, el_target = math.radians(135.0), math.radians(10.0)
            wr_target = math.radians(45.0) if t >= 0.55 else math.radians(-20.0)

        sh_q, sh_qd = sh_coord.getValue(state), sh_coord.getSpeedValue(state)
        el_q, el_qd = el_coord.getValue(state), el_coord.getSpeedValue(state)

        sh_tau = profile["kp_sh"] * (sh_target - sh_q) - profile["kd_sh"] * sh_qd
        el_tau = profile["kp_el"] * (el_target - el_q) - profile["kd_el"] * el_qd

        sh_act.setOverrideActuation(state, sh_tau)
        el_act.setOverrideActuation(state, el_tau)

        wr_deg = 0.0
        if wr_act and wr_coord:
            wr_q, wr_qd = wr_coord.getValue(state), wr_coord.getSpeedValue(state)
            wr_tau = 4.0 * (wr_target - wr_q) - 0.8 * wr_qd
            wr_act.setOverrideActuation(state, wr_tau)
            wr_deg = math.degrees(wr_q)

        state = manager.integrate(t)

        pos = hand_body.getPositionInGround(state)
        vel = hand_body.getLinearVelocityInGround(state)
        vx, vy, vz = vel.get(0), vel.get(1), vel.get(2)
        speed = math.sqrt(vx**2 + vy**2 + vz**2)
        hand_traj.append((t, pos.get(0), pos.get(1), pos.get(2)))

        if 0.35 <= t <= 0.90 and vy > 0 and speed > best_speed:
            best_speed = speed
            v_horiz = math.hypot(vx, vz)
            release_data = (t, pos.get(1) + SHOULDER_HEIGHT_OFFSET, v_horiz, vy, speed)
            release_3d = (t, pos.get(0), pos.get(1), pos.get(2), vx, vy, vz)

        kx.q(
            "`kinematics insert",
            [
                kx.SymbolAtom(shot_id),
                t,
                math.degrees(sh_q),
                math.degrees(el_q),
                wr_deg,
                sh_tau,
                el_tau,
                pos.get(1),
                speed,
            ],
        )

    if shot_id == "tuned":
        build_3d_scene_and_motion(manager.getStatesTable(), hand_traj, release_3d)

    t_rel, y0, v_horiz, vy, speed = release_data
    v_h = max(v_horiz * IMPULSE_SCALE, 0.5)
    v_y = vy * IMPULSE_SCALE
    launch_speed = math.hypot(v_h, v_y)
    launch_angle = math.degrees(math.atan2(v_y, v_h))
    peak_arc = y0 + (v_y**2) / (2 * G)

    t_rim = HOOP_DIST / v_h
    y_at_rim = y0 + v_y * t_rim - 0.5 * G * (t_rim**2)
    verdict = "MAKE" if abs(y_at_rim - HOOP_HEIGHT) <= 0.35 else "MISS"

    kx.q(
        "`shots insert",
        [
            kx.SymbolAtom(shot_id),
            t_rel,
            launch_speed,
            launch_angle,
            peak_arc,
            y_at_rim,
            kx.SymbolAtom(verdict),
        ],
    )
    return {"id": shot_id, "y0": y0, "v_h": v_h, "v_y": v_y, "verdict": verdict}


print("Running 3-shot PD benchmark & streaming to kdb+...")
arcs = [run_shot(p) for p in PROFILES]

print("\n--- kdb+ Multi-Shot Kinematics Benchmark ---")
print(
    kx.q(
        "select frames:count i, peakHandY:max handY, maxSpeed:max handSpeed, peakShTorque:max shoulderTorque by shotId from kinematics"
    )
)

print("\n--- kdb+ Virtual Basketball Shot Outcomes ---")
print(kx.q("shots"))

df_kin = kx.q("kinematics").pd()
fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 10))

tuned = df_kin[df_kin["shotId"] == "tuned"]
ax1.plot(tuned["simTime"], tuned["shoulderElv"], label="Shoulder Elevation (°)")
ax1.plot(tuned["simTime"], tuned["elbowFlex"], label="Elbow Flexion (°)")
if tuned["wristFlex"].abs().max() > 0.01:
    ax1.plot(tuned["simTime"], tuned["wristFlex"], label="Wrist Flexion (°)")
ax1.axvline(
    0.35, color="gray", linestyle="--", alpha=0.6, label="Release Trigger (0.35s)"
)
ax1.set_ylabel("Angle (deg)")
ax1.set_title("Tuned Shot Joint Kinematics (Queried from kdb+)")
ax1.legend(loc="upper right")
ax1.grid(True)

for pid in ["underdamped", "tuned", "overdamped"]:
    sub = df_kin[df_kin["shotId"] == pid]
    ax2.plot(sub["simTime"], sub["handY"], label=f"{pid}")
ax2.set_xlabel("Simulation Time (s)")
ax2.set_ylabel("Hand Height Y (m)")
ax2.set_title("PD Controller Benchmark: Hand Height Across Gain Profiles")
ax2.legend()
ax2.grid(True)

for arc in arcs:
    t_vals = [k * 0.02 for k in range(100)]
    xs = [arc["v_h"] * t for t in t_vals]
    ys = [arc["y0"] + arc["v_y"] * t - 0.5 * G * t**2 for t in t_vals]
    valid = [(x, y) for x, y in zip(xs, ys) if y >= 0 and x <= HOOP_DIST + 1.0]
    if valid:
        vx, vy = zip(*valid)
        ax3.plot(vx, vy, label=f"{arc['id']} ({arc['verdict']})")

ax3.scatter(
    [HOOP_DIST], [HOOP_HEIGHT], color="red", s=80, zorder=5, label="Hoop (3.05m)"
)
ax3.set_xlabel("Horizontal Distance (m)")
ax3.set_ylabel("Ball Height (m)")
ax3.set_title("Virtual Basketball Flight Arcs (Derived from OpenSim Release Velocity)")
ax3.legend()
ax3.grid(True)

plt.tight_layout()
plt.savefig("shot_telemetry.png", dpi=150)
print("\nSaved shot_motion.sto (tuned) and 3-panel shot_telemetry.png.")
