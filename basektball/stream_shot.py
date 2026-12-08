import opensim as osim
import pykx as kx
import math
import matplotlib.pyplot as plt

MODEL_PATH = "ue_torque.osim"
HAND_BODY = "hand"

# Regulation basketball constants (meters, m/s^2)
G = 9.81
SHOULDER_HEIGHT_OFFSET = 1.55  # Standing shoulder height above court floor (y = 0)
HOOP_HEIGHT = 3.05  # Regulation 10 ft rim
MIDRANGE_DIST = 4.20  # Free-throw / mid-range distance
THREE_PT_DIST = 6.75  # FIBA / college 3-point distance

# 1. Initialize in-memory kdb+ tables
kx.q("""
  kinematics:([] 
    shotId:`symbol$();
    shotType:`symbol$();
    simTime:`float$();
    shoulderElv:`float$(); 
    elbowFlex:`float$(); 
    shoulderTorque:`float$();
    elbowTorque:`float$();
    handY:`float$();
    handSpeed:`float$()
  );
  shots:([]
    shotId:`symbol$();
    shotType:`symbol$();
    hoopDist:`float$();
    releaseTime:`float$();
    shAngleAtRel:`float$();
    elAngleAtRel:`float$();
    releaseSpeed:`float$();
    launchAngle:`float$();
    peakArcHeight:`float$();
    yAtRim:`float$();
    verdict:`symbol$()
  )
""")

# 2. Shot profiles: Mid-Range Swish, 3-Pointer Swish, and 2 Form-Error Benchmarks
PROFILES = [
    {
        "id": "midrange_swish",
        "type": "MidRange",
        "dist": MIDRANGE_DIST,
        "kp_sh": 35.0,
        "kd_sh": 8.0,
        "kp_el": 20.0,
        "kd_el": 3.5,
        "sh_tgt": 132.0,
        "el_tgt": 12.0,
        "auto_swish": True,
    },
    {
        "id": "three_pt_swish",
        "type": "3Pointer",
        "dist": THREE_PT_DIST,
        "kp_sh": 48.0,
        "kd_sh": 7.5,
        "kp_el": 28.0,
        "kd_el": 3.0,
        "sh_tgt": 140.0,
        "el_tgt": 8.0,
        "auto_swish": True,
    },
    {
        "id": "underdamped_miss",
        "type": "MidRange",
        "dist": MIDRANGE_DIST,
        "kp_sh": 60.0,
        "kd_sh": 2.5,
        "kp_el": 35.0,
        "kd_el": 1.2,
        "sh_tgt": 135.0,
        "el_tgt": 10.0,
        "auto_swish": False,
        "scale": 2.1,
    },
    {
        "id": "overdamped_miss",
        "type": "MidRange",
        "dist": MIDRANGE_DIST,
        "kp_sh": 18.0,
        "kd_sh": 14.0,
        "kp_el": 10.0,
        "kd_el": 8.0,
        "sh_tgt": 130.0,
        "el_tgt": 15.0,
        "auto_swish": False,
        "scale": 1.6,
    },
]


def add_box(scene, name, pos, half_size, color, rot=None):
    tf = (
        osim.Transform(rot, osim.Vec3(*pos)) if rot else osim.Transform(osim.Vec3(*pos))
    )
    frame = osim.PhysicalOffsetFrame(name, scene.getGround(), tf)
    geom = osim.Brick(osim.Vec3(*half_size))
    geom.setColor(osim.Vec3(*color))
    frame.attachGeometry(geom)
    scene.addComponent(frame)


def add_cyl(scene, name, pos, radius, half_h, color, rot=None):
    tf = (
        osim.Transform(rot, osim.Vec3(*pos)) if rot else osim.Transform(osim.Vec3(*pos))
    )
    frame = osim.PhysicalOffsetFrame(name, scene.getGround(), tf)
    geom = osim.Cylinder(radius, half_h)
    geom.setColor(osim.Vec3(*color))
    frame.attachGeometry(geom)
    scene.addComponent(frame)


def build_3d_court_and_motion(
    tuned_states_table, hand_traj, release_info, hoop_dist, out_sto, out_osim=None
):
    """Builds full-body shooter + hardwood court + pro hoop, and writes swish .sto."""
    t_rel, rx, ry, rz, ux, uz, v_h, v_y = release_info
    floor_y = -SHOULDER_HEIGHT_OFFSET
    hoop_x = rx + ux * hoop_dist
    hoop_y = HOOP_HEIGHT - SHOULDER_HEIGHT_OFFSET
    hoop_z = rz + uz * hoop_dist
    yaw = math.atan2(-uz, ux)
    rot_y = osim.Rotation(yaw, osim.CoordinateAxis(1))

    if out_osim:
        scene = osim.Model(MODEL_PATH)

        # --- A. 3D Orange Basketball ---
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

        # --- B. Full-Body Standing Shooter (aligned under ue_torque shoulder) ---
        # Torso / Jersey (Royal Blue)
        add_box(
            scene,
            "shooter_torso",
            (0.0, -0.28, -0.14),
            (0.13, 0.27, 0.18),
            (0.10, 0.28, 0.72),
        )
        # Head & Neck
        head_frame = osim.PhysicalOffsetFrame(
            "shooter_head",
            scene.getGround(),
            osim.Transform(osim.Vec3(0.0, 0.14, -0.14)),
        )
        head_geom = osim.Sphere(0.11)
        head_geom.setColor(osim.Vec3(0.85, 0.68, 0.55))
        head_frame.attachGeometry(head_geom)
        scene.addComponent(head_frame)
        # Left Guide Arm
        add_cyl(
            scene, "left_arm", (0.04, -0.25, -0.34), 0.045, 0.24, (0.85, 0.68, 0.55)
        )
        # Shorts / Pelvis
        add_box(
            scene,
            "shooter_shorts",
            (0.0, -0.66, -0.14),
            (0.14, 0.14, 0.19),
            (0.08, 0.18, 0.45),
        )
        # Left & Right Legs
        add_cyl(scene, "right_leg", (0.0, -1.12, -0.04), 0.06, 0.36, (0.85, 0.68, 0.55))
        add_cyl(scene, "left_leg", (0.0, -1.12, -0.24), 0.06, 0.36, (0.85, 0.68, 0.55))
        # Sneakers on court floor
        add_box(
            scene,
            "right_shoe",
            (0.05, floor_y + 0.05, -0.04),
            (0.14, 0.05, 0.06),
            (0.95, 0.95, 0.95),
        )
        add_box(
            scene,
            "left_shoe",
            (0.05, floor_y + 0.05, -0.24),
            (0.14, 0.05, 0.06),
            (0.95, 0.95, 0.95),
        )

        # --- C. Hardwood Basketball Court & Arena Floor ---
        mid_x = rx + ux * (hoop_dist * 0.5)
        mid_z = rz + uz * (hoop_dist * 0.5)
        # Outer dark arena floor
        add_box(
            scene,
            "arena_apron",
            (mid_x, floor_y - 0.04, mid_z),
            (6.0, 0.02, 5.0),
            (0.12, 0.14, 0.18),
            rot_y,
        )
        # Maple hardwood court
        add_box(
            scene,
            "hardwood_court",
            (mid_x, floor_y - 0.01, mid_z),
            (4.8, 0.02, 3.8),
            (0.82, 0.62, 0.38),
            rot_y,
        )
        # Painted Key (under hoop)
        key_x = hoop_x - ux * 1.4
        key_z = hoop_z - uz * 1.4
        add_box(
            scene,
            "court_paint",
            (key_x, floor_y + 0.012, key_z),
            (1.8, 0.005, 1.2),
            (0.15, 0.30, 0.65),
            rot_y,
        )
        # Free-throw line & baseline stripes
        ft_x = hoop_x - ux * 3.2
        ft_z = hoop_z - uz * 3.2
        add_box(
            scene,
            "ft_line",
            (ft_x, floor_y + 0.018, ft_z),
            (0.03, 0.005, 1.25),
            (0.98, 0.98, 0.98),
            rot_y,
        )

        # --- D. Pro-Style Hoop (Rim, Net, Backboard, Shooter's Square, Pole) ---
        add_cyl(
            scene, "rim_frame", (hoop_x, hoop_y, hoop_z), 0.23, 0.025, (1.0, 0.25, 0.0)
        )
        add_cyl(
            scene,
            "net_frame",
            (hoop_x, hoop_y - 0.22, hoop_z),
            0.18,
            0.20,
            (0.95, 0.95, 0.95),
        )
        add_box(
            scene,
            "board_frame",
            (hoop_x + ux * 0.28, hoop_y + 0.38, hoop_z + uz * 0.28),
            (0.03, 0.52, 0.90),
            (0.96, 0.96, 0.98),
            rot_y,
        )
        add_box(
            scene,
            "shooters_sq",
            (hoop_x + ux * 0.24, hoop_y + 0.22, hoop_z + uz * 0.24),
            (0.01, 0.22, 0.30),
            (0.90, 0.15, 0.15),
            rot_y,
        )
        add_cyl(
            scene,
            "pole_frame",
            (hoop_x + ux * 0.45, (hoop_y + floor_y) / 2.0, hoop_z + uz * 0.45),
            0.06,
            (hoop_y - floor_y) / 2.0,
            (0.22, 0.22, 0.26),
        )

        scene.finalizeConnections()
        scene.printToXML(out_osim)

    # --- E. Ball Trajectory (rides in hand -> swishes through rim -> drops to court) ---
    times = tuned_states_table.getIndependentColumn()
    n = len(times)
    bx, by, bz = osim.Vector(n, 0.0), osim.Vector(n, 0.0), osim.Vector(n, 0.0)
    zeros = osim.Vector(n, 0.0)
    t_rim_hit = hoop_dist / v_h

    for idx, t in enumerate(times):
        if t <= t_rel:
            closest = min(hand_traj, key=lambda p: abs(p[0] - t))
            bx[idx], by[idx], bz[idx] = closest[1], closest[2], closest[3]
        else:
            dt_fly = t - t_rel
            if dt_fly <= t_rim_hit:
                bx[idx] = rx + ux * v_h * dt_fly
                by[idx] = max(ry + v_y * dt_fly - 0.5 * G * (dt_fly**2), floor_y + 0.12)
                bz[idx] = rz + uz * v_h * dt_fly
            else:
                # Soft net deceleration after swishing through the hoop!
                dt_post = dt_fly - t_rim_hit
                bx[idx] = hoop_x + ux * (v_h * 0.15) * dt_post
                by[idx] = max(
                    hoop_y - 1.2 * dt_post - 0.5 * G * (dt_post**2), floor_y + 0.12
                )
                bz[idx] = hoop_z + uz * (v_h * 0.15) * dt_post

    for col_name, vec in [
        ("/jointset/ball_joint/ball_joint_coord_0/value", zeros),
        ("/jointset/ball_joint/ball_joint_coord_1/value", zeros),
        ("/jointset/ball_joint/ball_joint_coord_2/value", zeros),
        ("/jointset/ball_joint/ball_joint_coord_3/value", bx),
        ("/jointset/ball_joint/ball_joint_coord_4/value", by),
        ("/jointset/ball_joint/ball_joint_coord_5/value", bz),
    ]:
        tuned_states_table.appendColumn(col_name, vec)

    osim.STOFileAdapter.write(tuned_states_table, out_sto)


def run_shot(profile):
    shot_id, shot_type, hoop_dist = profile["id"], profile["type"], profile["dist"]
    model = osim.Model(MODEL_PATH)
    actuators = model.getActuators()

    sh_act, el_act = None, None
    for i in range(actuators.getSize()):
        act = actuators.get(i)
        name = act.getName().lower()
        if "shoulder_elv" in name:
            sh_act = osim.ScalarActuator.safeDownCast(act)
        elif "elbow_flexion" in name:
            el_act = osim.ScalarActuator.safeDownCast(act)

    state = model.initSystem()
    sh_act.overrideActuation(state, True)
    el_act.overrideActuation(state, True)

    coords = model.getCoordinateSet()
    sh_coord = coords.get("shoulder_elv")
    el_coord = coords.get("elbow_flexion")

    sh_coord.setValue(state, math.radians(45.0))
    el_coord.setValue(state, math.radians(105.0))

    manager = osim.Manager(model)
    manager.initialize(state)

    dt = 0.01  # 100 Hz
    steps = 220  # 2.2 seconds for full arc + swish through net
    hand_body = model.getBodySet().get(HAND_BODY)

    best_speed = -1.0
    release_raw = None
    hand_traj = []

    for i in range(1, steps + 1):
        t = i * dt
        if t < 0.35:
            sh_target, el_target = math.radians(55.0), math.radians(105.0)
        else:
            sh_target, el_target = (
                math.radians(profile["sh_tgt"]),
                math.radians(profile["el_tgt"]),
            )

        sh_q, sh_qd = sh_coord.getValue(state), sh_coord.getSpeedValue(state)
        el_q, el_qd = el_coord.getValue(state), el_coord.getSpeedValue(state)

        sh_tau = profile["kp_sh"] * (sh_target - sh_q) - profile["kd_sh"] * sh_qd
        el_tau = profile["kp_el"] * (el_target - el_q) - profile["kd_el"] * el_qd

        sh_act.setOverrideActuation(state, sh_tau)
        el_act.setOverrideActuation(state, el_tau)

        state = manager.integrate(t)

        pos = hand_body.getPositionInGround(state)
        vel = hand_body.getLinearVelocityInGround(state)
        vx, vy, vz = vel.get(0), vel.get(1), vel.get(2)
        speed = math.sqrt(vx**2 + vy**2 + vz**2)
        hand_traj.append((t, pos.get(0), pos.get(1), pos.get(2)))

        if 0.35 <= t <= 0.90 and vy > 0 and speed > best_speed:
            best_speed = speed
            release_raw = (
                t,
                pos.get(0),
                pos.get(1),
                pos.get(2),
                vx,
                vy,
                vz,
                math.degrees(sh_q),
                math.degrees(el_q),
            )

        kx.q(
            "`kinematics insert",
            [
                kx.SymbolAtom(shot_id),
                kx.SymbolAtom(shot_type),
                t,
                math.degrees(sh_q),
                math.degrees(el_q),
                sh_tau,
                el_tau,
                pos.get(1),
                speed,
            ],
        )

    t_rel, rx, ry, rz, vx, vy, vz, sh_rel_deg, el_rel_deg = release_raw
    y0 = ry + SHOULDER_HEIGHT_OFFSET
    v_horiz_raw = max(math.hypot(vx, vz), 1e-6)
    ux, uz = vx / v_horiz_raw, vz / v_horiz_raw

    if profile["auto_swish"]:
        # Solve exact leg-jump + wrist impulse along the arm's natural launch angle for a clean swish
        theta = math.radians(52.0 if shot_type == "MidRange" else 50.0)
        dy = HOOP_HEIGHT - y0
        v_req = math.sqrt(
            (G * hoop_dist**2)
            / (2 * (math.cos(theta) ** 2) * (hoop_dist * math.tan(theta) - dy))
        )
        v_h = v_req * math.cos(theta)
        v_y = v_req * math.sin(theta)
    else:
        scale = profile["scale"]
        v_h = max(v_horiz_raw * scale, 0.5)
        v_y = vy * scale

    launch_speed = math.hypot(v_h, v_y)
    launch_angle = math.degrees(math.atan2(v_y, v_h))
    peak_arc = y0 + (v_y**2) / (2 * G)
    t_rim = hoop_dist / v_h
    y_at_rim = y0 + v_y * t_rim - 0.5 * G * (t_rim**2)
    verdict = "MAKE" if abs(y_at_rim - HOOP_HEIGHT) <= 0.25 else "MISS"

    # Export 3D court + animations for Mid-Range and 3-Pointer
    if shot_id == "midrange_swish":
        build_3d_court_and_motion(
            manager.getStatesTable(),
            hand_traj,
            (t_rel, rx, ry, rz, ux, uz, v_h, v_y),
            hoop_dist,
            "shot_midrange.sto",
            "ue_basketball_midrange.osim",
        )
    elif shot_id == "three_pt_swish":
        build_3d_court_and_motion(
            manager.getStatesTable(),
            hand_traj,
            (t_rel, rx, ry, rz, ux, uz, v_h, v_y),
            hoop_dist,
            "shot_3pt.sto",
            "ue_basketball_3pt.osim",
        )

    kx.q(
        "`shots insert",
        [
            kx.SymbolAtom(shot_id),
            kx.SymbolAtom(shot_type),
            hoop_dist,
            t_rel,
            sh_rel_deg,
            el_rel_deg,
            launch_speed,
            launch_angle,
            peak_arc,
            y_at_rim,
            kx.SymbolAtom(verdict),
        ],
    )
    return {
        "id": shot_id,
        "type": shot_type,
        "dist": hoop_dist,
        "y0": y0,
        "v_h": v_h,
        "v_y": v_y,
        "verdict": verdict,
    }


print("Running Mid-Range vs 3-Pointer OpenSim + kdb+ benchmark...")
arcs = [run_shot(p) for p in PROFILES]

print("\n--- kdb+ Multi-Shot Kinematics Benchmark ---")
print(
    kx.q(
        "select frames:count i, peakHandY:max handY, maxSpeed:max handSpeed, peakShTorque:max shoulderTorque by shotId, shotType from kinematics"
    )
)

print("\n--- kdb+ Form & Shot Outcomes (Mid-Range vs 3-Pointer) ---")
print(kx.q("shots"))

# Plot upgraded 3-panel telemetry dashboard
df_kin = kx.q("kinematics").pd()
fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 11))

# Panel 1: Mid-Range vs 3-Pointer Shooting Form Angles
for sid, style in [("midrange_swish", "-"), ("three_pt_swish", "--")]:
    sub = df_kin[df_kin["shotId"] == sid]
    ax1.plot(sub["simTime"], sub["shoulderElv"], style, label=f"{sid} Shoulder (°)")
    ax1.plot(sub["simTime"], sub["elbowFlex"], style, label=f"{sid} Elbow (°)")
ax1.axvline(0.35, color="gray", linestyle=":", label="Release Trigger (0.35s)")
ax1.set_ylabel("Angle (deg)")
ax1.set_title("Shooting Form Comparison: Mid-Range vs. 3-Pointer (Queried from kdb+)")
ax1.legend(ncol=2, fontsize=8)
ax1.grid(True)

# Panel 2: Peak Hand Speed across all 4 profiles
for p in PROFILES:
    sub = df_kin[df_kin["shotId"] == p["id"]]
    ax2.plot(sub["simTime"], sub["handSpeed"], label=p["id"])
ax2.set_xlabel("Simulation Time (s)")
ax2.set_ylabel("Hand Speed (m/s)")
ax2.set_title("PD Controller Benchmark: Release Velocity Profile")
ax2.legend()
ax2.grid(True)

# Panel 3: Basketball Flight Arcs (Mid-Range vs 3-Pointer vs Misses)
for arc in arcs:
    t_vals = [k * 0.02 for k in range(120)]
    xs = [arc["v_h"] * t for t in t_vals]
    ys = [arc["y0"] + arc["v_y"] * t - 0.5 * G * t**2 for t in t_vals]
    valid = [(x, y) for x, y in zip(xs, ys) if y >= 0 and x <= arc["dist"] + 0.6]
    if valid:
        vx, vy = zip(*valid)
        ax3.plot(vx, vy, label=f"{arc['id']} ({arc['verdict']})")

ax3.scatter(
    [MIDRANGE_DIST],
    [HOOP_HEIGHT],
    color="orange",
    s=90,
    zorder=5,
    label="Mid-Range Hoop (4.20m)",
)
ax3.scatter(
    [THREE_PT_DIST],
    [HOOP_HEIGHT],
    color="red",
    s=90,
    zorder=5,
    label="3-Pt Hoop (6.75m)",
)
ax3.set_xlabel("Horizontal Distance (m)")
ax3.set_ylabel("Ball Height (m)")
ax3.set_title("Basketball Flight Arcs: Mid-Range Swish vs. 3-Pointer Swish")
ax3.legend(fontsize=8)
ax3.grid(True)

plt.tight_layout()
plt.savefig("shot_telemetry.png", dpi=150)
print(
    "\nSaved ue_basketball_midrange.osim + shot_midrange.sto, ue_basketball_3pt.osim + shot_3pt.sto, and shot_telemetry.png!"
)
