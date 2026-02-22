import os
import sys
import traci
import matplotlib.pyplot as plt
import numpy as np

# --- 1. SETUP SUMO PATH ---
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Error: Please set 'SUMO_HOME' environment variable.")

def run_gap_simulation(scenario_name):
    print(f"Starting {scenario_name} Safety Gap Analysis...")
    
    # Use 'sumo' for speed (no GUI needed for data collection)
    sumoCmd = ["sumo", "-c", "v2v.sumocfg", "--no-step-log", "true", "--random"]
    traci.start(sumoCmd)
    
    step = 0
    crash_time = 150
    crash_occurred = False
    
    # Dictionary to store the MINIMUM gap observed for each vehicle
    # Format: { "vehicle_id": 1000.0 } (start with a huge number)
    min_gaps = {}
    
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        vehicles = traci.vehicle.getIDList()
        
        # --- CRASH INJECTION ---
        if step == crash_time and len(vehicles) > 0:
            lead_veh = vehicles[0]
            traci.vehicle.setSpeed(lead_veh, 0)
            try: traci.vehicle.setColor(lead_veh, (255, 0, 0))
            except: pass
            crash_occurred = True

        # --- V2V LOGIC (Early Warning) ---
        if scenario_name == "V2V" and crash_occurred:
            for veh in vehicles:
                # Simple logic: If crash happened, everyone slows down gently
                if traci.vehicle.getSpeed(veh) > 0:
                     # 0.95 deceleration factor (gentle braking)
                    traci.vehicle.setSpeed(veh, traci.vehicle.getSpeed(veh) * 0.95)

        # --- DATA COLLECTION: MEASURE GAPS ---
        if crash_occurred:
            for veh in vehicles:
                # Initialize tracking for new vehicles
                if veh not in min_gaps:
                    min_gaps[veh] = 1000.0 # Start high
                
                # Get leader info: (leader_id, gap_distance)
                leader_info = traci.vehicle.getLeader(veh)
                
                # If there is a leader ahead (distance is not None)
                if leader_info is not None:
                    gap = leader_info[1] # The distance to leader in meters
                    
                    # Update minimum if this is the closest we've been
                    if gap < min_gaps[veh]:
                        min_gaps[veh] = gap

        step += 1
        if step > 500: break

    traci.close()
    
    # Sort results by vehicle index (f1.0, f1.1, f1.2...)
    # We only care about cars BEHIND the crash (index > 0)
    sorted_gaps = []
    # Extract index from ID "f1.X" to sort correctly
    sorted_ids = sorted(min_gaps.keys(), key=lambda x: int(x.split('.')[1]))
    
    for vid in sorted_ids:
        # Skip the crash car itself (f1.0)
        if vid != "f1.0":
            sorted_gaps.append(min_gaps[vid])
            
    return sorted_gaps

# --- RUN SIMULATIONS ---
print("Running Legacy Scenario...")
leg_gaps = run_gap_simulation("Legacy")

print("Running V2V Scenario...")
v2v_gaps = run_gap_simulation("V2V")

# --- PLOTTING ---
plt.style.use('bmh')
plt.figure(figsize=(10, 6))

# X-Axis: The Vehicle Index (1st car behind crash, 2nd car, etc.)
x_axis = range(1, len(leg_gaps) + 1)

# Plot Bar Chart Comparison
width = 0.35
plt.bar([x - width/2 for x in x_axis], leg_gaps, width, label='Legacy (Risk of Collision)', color='red', alpha=0.7)
plt.bar([x + width/2 for x in x_axis], v2v_gaps, width, label='V2V (Safe Buffer)', color='green', alpha=0.7)

plt.title('Minimum Safety Gap During Emergency Braking')
plt.xlabel('Vehicle Position in Queue (Index)')
plt.ylabel('Minimum Gap to Leader (meters)')
plt.legend()
plt.grid(True)

# Add a "Danger Zone" line
plt.axhline(y=2.5, color='black', linestyle='--', linewidth=2, label='Min Safe Stopping Distance (2.5m)')
plt.text(len(leg_gaps)/2, 3, "CRITICAL SAFETY THRESHOLD", color='black', fontweight='bold', ha='center')

plt.show()