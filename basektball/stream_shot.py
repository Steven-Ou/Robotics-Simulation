import opensim as osim
import pykx as kx
import math
import matplotlib.pyplot as plt

MODEL_PATH = "ue_torque.osim"
HAND_BODY = "hand"

# 1. Initialize in-memory kdb+ table
kx.q("""
  kinematics:([] 
    simTime:`float$();
    shoulderElv:`float$(); 
    elbowFlex:`float$(); 
    shoulderTorque:`float$();
    elbowTorque:`float$();
    handX:`float$(); 
    handY:`float$(); 
    handZ:`float$()
  )
""")

# 2. Load model and attach controllable actuators
model = osim.Model(MODEL_PATH)
actuators = model.getActuators()

# Find shoulder and elbow actuators automatically
sh_act, el_act = None, None
for i in range(actuators.getSize()):
    act = actuators.get(i)
    name = act.getName().lower()
    if "shoulder_elv" in name:
        sh_act = act
    elif "elbow_flexion" in name:
        el_act = act

if not sh_act or not el_act:
    names = [actuators.get(i).getName() for i in range(actuators.getSize())]
    raise RuntimeError(f"Could not auto-match actuators. Available: {names}")

sh_act = osim.ScalarActuator.safeDownCast(sh_act)
el_act = osim.ScalarActuator.safeDownCast(el_act)

state = model.initSystem()
sh_act.overrideActuation(state, True)
el_act.overrideActuation(state, True)
manager = osim.Manager(model)
manager.initialize(state)

# 3. PD Controller targets (radians) & gains for a shooting motion
sh_target = math.radians(120.0)  # High release angle
el_target = math.radians(15.0)   # Clean follow-through extension
kp_sh, kd_sh = 18.0, 6.0         # Gentler shoulder lift + damping
kp_el, kd_el = 10.0, 3.0         # Smooth elbow snap

dt = 0.01  # 100 Hz
steps = 150
print(f"Running {steps}-frame PD-controlled shot & streaming to kdb+...")

coords = model.getCoordinateSet()
sh_coord = coords.get("shoulder_elv")
el_coord = coords.get("elbow_flexion")

for i in range(1, steps + 1):
    t = i * dt

    # Compute PD torques from current state
    sh_q, sh_qd = sh_coord.getValue(state), sh_coord.getSpeedValue(state)
    el_q, el_qd = el_coord.getValue(state), el_coord.getSpeedValue(state)

    sh_tau = kp_sh * (sh_target - sh_q) - kd_sh * sh_qd
    el_tau = kp_el * (el_target - el_q) - kd_el * el_qd

    sh_act.setOverrideActuation(state, sh_tau)
    el_act.setOverrideActuation(state, el_tau)

    # Step physics forward
    state = manager.integrate(t)

    # Extract telemetry & insert into kdb+
    pos = model.getBodySet().get(HAND_BODY).getPositionInGround(state)
    kx.q(
        "`kinematics insert",
        [
            t,
            math.degrees(sh_q),
            math.degrees(el_q),
            sh_tau,
            el_tau,
            pos.get(0),
            pos.get(1),
            pos.get(2),
        ],
    )

# 4. Query kdb+ for presentation stats
print("\n--- kdb+ Telemetry Summary ---")
print("Total rows logged:", kx.q("count kinematics"))
print("\nPeak Hand Height (Shot Apex):")
print(kx.q("select from kinematics where handY = max handY"))

# 5. Export motion file for OpenSim GUI
osim.STOFileAdapter.write(manager.getStatesTable(), "shot_motion.sto")
print("\nSaved shot_motion.sto for OpenSim GUI playback.")

# 6. Pull data from kdb+ to plot Slide 4 visual
df = kx.q("kinematics").pd()
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
ax1.plot(df["simTime"], df["shoulderElv"], label="Shoulder Elevation (°)")
ax1.plot(df["simTime"], df["elbowFlex"], label="Elbow Flexion (°)")
ax1.set_ylabel("Angle (deg)")
ax1.set_title("Robotic Basketball Shot Telemetry (Queried from kdb+)")
ax1.legend()
ax1.grid(True)

ax2.plot(df["simTime"], df["handY"], color="orange", label="Hand Height Y (m)")
ax2.set_xlabel("Simulation Time (s)")
ax2.set_ylabel("Height (m)")
ax2.legend()
ax2.grid(True)

plt.tight_layout()
plt.savefig("shot_telemetry.png", dpi=150)
print("Saved shot_telemetry.png for your presentation.")
