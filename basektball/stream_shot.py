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
HOOP_DIST = 4.20  # Mid-range / free-throw distance

# 1. Initialize in-memory kdb+ tables (frame telemetry + shot outcomes)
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

# 2. Define 3 PD controller profiles for the multi-shot kdb+ benchmark
PROFILES = [
    {"id": "underdamped", "kp_sh": 55.0, "kd_sh": 3.0, "kp_el": 30.0, "kd_el": 1.5},
    {"id": "tuned", "kp_sh": 35.0, "kd_sh": 8.0, "kp_el": 20.0, "kd_el": 3.5},
    {"id": "overdamped", "kp_sh": 20.0, "kd_sh": 14.0, "kp_el": 12.0, "kd_el": 8.0},
]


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

    if not sh_act or not el_act:
        names = [actuators.get(i).getName() for i in range(actuators.getSize())]
        raise RuntimeError(
            f"Could not match shoulder/elbow actuators. Available: {names}"
        )

    state = model.initSystem()
    sh_act.overrideActuation(state, True)
    el_act.overrideActuation(state, True)
    if wr_act:
        wr_act.overrideActuation(state, True)

    coords = model.getCoordinateSet()
    sh_coord = coords.get("shoulder_elv")
    el_coord = coords.get("elbow_flexion")
    wr_coord = coords.get("wrist_flex") if coords.contains("wrist_flex") else None

    # Initial cocked "shooting pocket" pose
    sh_coord.setValue(state, math.radians(45.0))
    el_coord.setValue(state, math.radians(105.0))
    if wr_coord:
        wr_coord.setValue(state, math.radians(-30.0))  # Cocked wrist back

    manager = osim.Manager(model)
    manager.initialize(state)

    dt = 0.01  # 100 Hz
    steps = 150
    hand_body = model.getBodySet().get(HAND_BODY)

    # Track peak release velocity during Phase 2
    best_speed = -1.0
    release_data = None

    for i in range(1, steps + 1):
        t = i * dt

        # Phase 1 (0.00s - 0.35s): Hold cocked shooting pocket
        # Phase 2 (0.35s - 1.50s): Drive shoulder overhead & extend elbow
        # Phase 3 (0.55s - 1.50s): Snap wrist downward ("gooseneck" follow-through)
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

        # Capture release point at peak upward hand speed during Phase 2
        if 0.35 <= t <= 0.90 and vy > 0 and speed > best_speed:
            best_speed = speed
            v_horiz = math.hypot(vx, vz)
            release_data = (t, pos.get(1) + SHOULDER_HEIGHT_OFFSET, v_horiz, vy, speed)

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

    # Export 3D motion file for the tuned shot
    if shot_id == "tuned":
        osim.STOFileAdapter.write(manager.getStatesTable(), "shot_motion.sto")

    # 3. Virtual basketball projectile physics from release point
    t_rel, y0, v_horiz, vy, speed = release_data
    # Scale hand speed slightly to account for wrist/finger-tip & leg jump impulse
    impulse_scale = 1.55
    v_h = max(v_horiz * impulse_scale, 0.5)
    v_y = vy * impulse_scale
    launch_speed = math.hypot(v_h, v_y)
    launch_angle = math.degrees(math.atan2(v_y, v_h))
    peak_arc = y0 + (v_y**2) / (2 * G)

    # Check height when ball reaches hoop distance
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

def build_3d_scene_and_motion(tuned_states_table, release_info):
    """Creates ue_basketball.osim with a 3D ball + hoop and updates shot_motion.sto."""
    t_rel, rx, ry, rz, vx, vy, vz, impulse_scale = release_info
    v_h = max(math.hypot(vx, vz) * impulse_scale, 0.5)
    ux, uz = (vx / max(math.hypot(vx, vz), 1e-6)), (vz / max(math.hypot(vx, vz), 1e-6))
    v_y = vy * impulse_scale

    # Place hoop directly along the arm's 3D release direction
    hoop_x = rx + ux * HOOP_DIST
    hoop_y = HOOP_HEIGHT - SHOULDER_HEIGHT_OFFSET
    hoop_z = rz + uz * HOOP_DIST

    scene = osim.Model(MODEL_PATH)

    # 1. Add 3D Orange Basketball with a FreeJoint
    ball_body = osim.Body("basketball", 0.62, osim.Vec3(0), osim.Inertia(0.005))
    ball_geom = osim.Sphere(0.12)
    ball_geom.setColor(osim.Vec3(0.95, 0.45, 0.1))
    ball_body.attachGeometry(ball_geom)
    ball_joint = osim.FreeJoint(
        "ball_joint", scene.getGround(), osim.Vec3(0), osim.Vec3(0),
        ball_body, osim.Vec3(0), osim.Vec3(0)
    )
    scene.addBody(ball_body)
    scene.addJoint(ball_joint)

    # 2. Add 3D Rim & Backboard attached to ground
    rim_frame = osim.PhysicalOffsetFrame(
        "rim_frame", scene.getGround(), osim.Transform(osim.Vec3(hoop_x, hoop_y, hoop_z))
    )
    rim = osim.Cylinder(0.23, 0.02)
    rim.setColor(osim.Vec3(1.0, 0.25, 0.0))
    rim_frame.attachGeometry(rim)
    scene.addComponent(rim_frame)

    board_frame = osim.PhysicalOffsetFrame(
        "board_frame", scene.getGround(),
        osim.Transform(osim.Vec3(hoop_x + ux * 0.28, hoop_y + 0.35, hoop_z + uz * 0.28))
    )
    board = osim.Brick(osim.Vec3(0.03, 0.55, 0.90))
    board.setColor(osim.Vec3(0.9, 0.9, 0.95))
    board_frame.attachGeometry(board)
    scene.addComponent(board_frame)

    scene.finalizeConnections()
    scene.printToXML("ue_basketball.osim")

    # 3. Append basketball 3D trajectory columns to shot_motion.sto
    times = tuned_states_table.getIndependentColumn()
    n = len(times)
    bx, by, bz = osim.Vector(n, 0.0), osim.Vector(n, 0.0), osim.Vector(n, 0.0)
    zeros = osim.Vector(n, 0.0)

    for idx, t in enumerate(times):
        if t <= t_rel:
            bx[idx], by[idx], bz[idx] = rx, ry, rz
        else:
            dt_fly = t - t_rel
            bx[idx] = rx + ux * v_h * dt_fly
            by[idx] = max(ry + v_y * dt_fly - 0.5 * G * (dt_fly ** 2), -SHOULDER_HEIGHT_OFFSET)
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
    print("Saved 3D scene: ue_basketball.osim + shot_motion.sto")
    
# Run all 3 profiles
print("Running 3-shot PD benchmark & streaming to kdb+...")
arcs = [run_shot(p) for p in PROFILES]

# 4. Run kdb+/q aggregation queries for Slide 4
print("\n--- kdb+ Multi-Shot Kinematics Benchmark ---")
print(
    kx.q(
        "select frames:count i, peakHandY:max handY, maxSpeed:max handSpeed, peakShTorque:max shoulderTorque by shotId from kinematics"
    )
)

print("\n--- kdb+ Virtual Basketball Shot Outcomes ---")
print(kx.q("shots"))

# 5. Plot 3-panel telemetry dashboard queried from kdb+
df_kin = kx.q("kinematics").pd()
fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 10))

# Panel 1: Tuned shot joint angles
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

# Panel 2: Multi-shot hand height comparison
for pid in ["underdamped", "tuned", "overdamped"]:
    sub = df_kin[df_kin["shotId"] == pid]
    ax2.plot(sub["simTime"], sub["handY"], label=f"{pid}")
ax2.set_xlabel("Simulation Time (s)")
ax2.set_ylabel("Hand Height Y (m)")
ax2.set_title("PD Controller Benchmark: Hand Height Across Gain Profiles")
ax2.legend()
ax2.grid(True)

# Panel 3: Virtual basketball projectile arcs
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
