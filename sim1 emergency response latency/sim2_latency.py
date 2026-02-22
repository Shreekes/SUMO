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

def run_latency_simulation(scenario_name):
    # Use 'sumo' for speed (no window), change to 'sumo-gui' to watch
    sumoCmd = ["sumo", "-c", "v2v.sumocfg", "--no-step-log", "true", "--random"]
    traci.start(sumoCmd)
    
    step = 0
    crash_step = 150
    crash_pos = 0
    crash_occurred = False
    
    # Dictionaries to store results: {vehicle_id: latency}
    latencies = {}
    distances = {}
    
    # Track which vehicles have already reacted to avoid double counting
    reacted_vehicles = set()

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        vehicles = traci.vehicle.getIDList()

        # --- CRASH INJECTION ---
        if step == crash_step and len(vehicles) > 0:
            lead_veh = vehicles[0]
            traci.vehicle.setSpeed(lead_veh, 0)
            try: traci.vehicle.setColor(lead_veh, (255, 0, 0))
            except: pass
            
            crash_pos = traci.vehicle.getPosition(lead_veh)[0]
            crash_occurred = True
            
            # Record Lead Vehicle "Reaction" (Instant)
            reacted_vehicles.add(lead_veh)

        # --- MEASURE REACTION TIMES ---
        if crash_occurred:
            for veh in vehicles:
                if veh in reacted_vehicles:
                    continue

                veh_pos = traci.vehicle.getPosition(veh)[0]
                dist_to_crash = crash_pos - veh_pos
                
                # Only look at vehicles BEHIND the crash (positive distance)
                if dist_to_crash <= 0:
                    continue

                # SCENARIO 1: LEGACY (Visual/Shockwave)
                # We consider "Reaction" when the car significantly decelerates
                # Deceleration threshold: -1.0 m/s^2 (Hard braking)
                if scenario_name == "Legacy":
                    accel = traci.vehicle.getAcceleration(veh)
                    if accel < -1.0: 
                        latency = (step - crash_step) # Time steps since crash
                        latencies[veh] = latency
                        distances[veh] = dist_to_crash
                        reacted_vehicles.add(veh)

                # SCENARIO 2: V2V (Digital Propagation)
                # We simulate the message travel time.
                # Latency = Processing (1 step) + Hop Delay (0.01s per 100m)
                # In simulation steps (1 step = 1 sec usually, but we assume 1 step = 100ms logic)
                if scenario_name == "V2V":
                    # Simple Model: 0.1s latency per 200m (very fast radio)
                    # This simulates the "Travel Time" of the LoRa packet
                    simulated_delay_steps = 1 + (dist_to_crash / 500.0) 
                    
                    if (step - crash_step) >= simulated_delay_steps:
                        latency = (step - crash_step)
                        latencies[veh] = latency
                        distances[veh] = dist_to_crash
                        reacted_vehicles.add(veh)
                        # Actually make the car slow down to visualize it if watching GUI
                        traci.vehicle.slowDown(veh, 0, 5)

        step += 1
        if step > 600: break # End if taking too long

    traci.close()
    
    # Sort data by distance for clean plotting
    sorted_dists = []
    sorted_lats = []
    # Convert dict to lists sorted by distance
    for veh, dist in sorted(distances.items(), key=lambda item: item[1]):
        sorted_dists.append(dist)
        sorted_lats.append(latencies[veh])
        
    return sorted_dists, sorted_lats

# --- RUN SIMULATIONS ---
print("Running Legacy Analysis...")
leg_dist, leg_lat = run_latency_simulation("Legacy")

print("Running V2V Analysis...")
v2v_dist, v2v_lat = run_latency_simulation("V2V")

# --- PLOTTING ---
plt.style.use('bmh')
plt.figure(figsize=(10, 6))

# Plot Legacy (Scatter + Line)
plt.plot(leg_dist, leg_lat, 'o-', color='red', label='Legacy (Shockwave Propagation)', markersize=4, alpha=0.7)

# Plot V2V (Scatter + Line)
plt.plot(v2v_dist, v2v_lat, 's-', color='green', label='V2V (Multi-Hop Radio)', markersize=4, linewidth=2)

plt.title('Emergency Response Latency vs. Distance from Incident')
plt.xlabel('Distance from Crash Site (meters)')
plt.ylabel('Response Latency (Simulation Steps)')
plt.legend()
plt.grid(True)

# Add Annotation
plt.annotate('Exponential Delay\n(Blind Zone)', xy=(500, 20), xytext=(600, 30),
             arrowprops=dict(facecolor='black', shrink=0.05))

plt.show()