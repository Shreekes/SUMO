import os
import sys
import traci
import matplotlib.pyplot as plt
import collections

# --- 1. SETUP SUMO PATH ---
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Error: Please set 'SUMO_HOME' environment variable.")

def run_throughput_sim(scenario_name):
    print(f"Starting {scenario_name} Throughput Analysis...")
    
    # Run in standard mode (no GUI) for faster data collection
    sumoCmd = ["sumo", "-c", "v2v.sumocfg", "--no-step-log", "true", "--random"]
    traci.start(sumoCmd)
    
    step = 0
    crash_time = 100
    crash_veh_id = "f1.0"
    crash_occurred = False
    
    # Store arrival counts per time bucket (e.g., every 30 seconds)
    bucket_size = 30
    arrivals_per_bucket = collections.defaultdict(int)
    
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        vehicles = traci.vehicle.getIDList()
        
        # --- CRASH INJECTION (Lane 0) ---
        if step == crash_time and crash_veh_id in vehicles:
            traci.vehicle.setSpeed(crash_veh_id, 0)
            traci.vehicle.setColor(crash_veh_id, (255, 0, 0))
            crash_occurred = True
            
        # --- SCENARIO LOGIC ---
        if crash_occurred:
            for veh in vehicles:
                if veh == crash_veh_id: continue
                
                # SCENARIO A: LEGACY (Late Merge)
                # Cars rely on default SUMO behavior: they drive up to the jam, 
                # stop, and struggle to merge. (No special code needed, SUMO does this).
                
                # SCENARIO B: V2V (Early Lane Change)
                if scenario_name == "V2V":
                    # If car is in the blocked lane (Lane 0) and detects signal
                    try:
                        lane_index = traci.vehicle.getLaneIndex(veh)
                        if lane_index == 0:
                            # Force lane change to Lane 1 immediately (Cooperative Navigation)
                            # 200 = change right now, Duration 100s
                            traci.vehicle.changeLane(veh, 1, 100)
                    except: pass

        # --- DATA COLLECTION ---
        # Count vehicles that finished the route in this step
        arrived_now = traci.simulation.getArrivedNumber()
        if arrived_now > 0:
            bucket = (step // bucket_size) * bucket_size
            arrivals_per_bucket[bucket] += arrived_now
            
        step += 1
        if step > 800: break

    traci.close()
    
    # Format data for plotting
    times = sorted(arrivals_per_bucket.keys())
    counts = [arrivals_per_bucket[t] for t in times]
    return times, counts

# --- RUN SIMULATIONS ---
print("Running Legacy Scenario...")
leg_time, leg_counts = run_throughput_sim("Legacy")

print("Running V2V Scenario...")
v2v_time, v2v_counts = run_throughput_sim("V2V")

# --- PLOTTING ---
plt.style.use('bmh')
plt.figure(figsize=(10, 6))

# Plot lines
plt.plot(leg_time, leg_counts, 'o-', color='red', linewidth=2, label='Legacy (Bottleneck Effect)')
plt.plot(v2v_time, v2v_counts, 's-', color='green', linewidth=2, label='V2V (Early Lane Change)')

plt.axvline(x=100, color='black', linestyle=':', label='Crash Event (t=100)')

plt.title('Traffic Throughput Recovery Analysis')
plt.xlabel('Simulation Time (seconds)')
plt.ylabel('Vehicles Arriving (per 30s interval)')
plt.legend()
plt.grid(True)

# Add annotation explaining the gap
plt.text(200, max(v2v_counts)*0.8, "V2V Maintains Flow", color='green', fontweight='bold')
plt.text(200, 1, "Legacy Flow Collapses", color='red', fontweight='bold')

plt.show()