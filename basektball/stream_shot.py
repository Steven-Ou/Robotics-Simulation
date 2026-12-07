import opensim as osim
import pykx as kx

MODEL_PATH = "ue_torque.osim"  # Update to your .osim filename
HAND_BODY = "hand"             # Common names: 'hand', 'radius', 'ulna'

# 1. Initialize in-memory kdb+ table via embedded PyKX
kx.q("""
  kinematics:([] 
    simTime:`float$();
    shoulderElv:`float$(); 
    elbowFlex:`float$(); 
    handX:`float$(); 
    handY:`float$(); 
    handZ:`float$()
  )
""")

# 2. Load OpenSim model & setup forward simulation
model = osim.Model(MODEL_PATH)
state = model.initSystem()
manager = osim.Manager(model)
manager.initialize(state)

dt = 0.01  # 100 Hz
steps = 150  # 1.5 seconds
print(f"Running {steps}-frame OpenSim simulation & streaming to kdb+...")

for i in range(1, steps + 1):
    t = i * dt
    state = manager.integrate(t)

    coords = model.getCoordinateSet()
    shoulder = coords.get("shoulder_elv").getValue(state) * (180.0 / 3.14159)
    elbow = coords.get("elbow_flexion").getValue(state) * (180.0 / 3.14159)

    pos = model.getBodySet().get(HAND_BODY).getPositionInGround(state)
    hx, hy, hz = pos.get(0), pos.get(1), pos.get(2)

    # Insert directly into kdb+ in-memory table
    kx.q("`kinematics insert", [t, shoulder, elbow, hx, hy, hz])

# 3. Query kdb+ directly for your presentation stats
print("\n--- kdb+ Telemetry Summary ---")
print("Total rows logged:", kx.q("count kinematics"))
print("\nPeak Hand Height (Shot Apex):")
print(kx.q("select from kinematics where handY = max handY"))

# 4. Export motion file for OpenSim GUI screen recording
osim.STOFileAdapter.write(manager.getStatesTable(), "shot_motion.sto")
print("\nSaved shot_motion.sto for OpenSim GUI playback.")