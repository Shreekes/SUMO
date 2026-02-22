import os
import sys
import traci
import matplotlib.pyplot as plt

# --- 1. SETUP SUMO PATH AUTOMATICALLY ---
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Error: Please set the 'SUMO_HOME' environment variable on your computer.")

# --- 2. SIMULATION LOGIC ---
def run_simulation(scenario_name):
    print(f"Starting Scenario: {scenario_name}")
    
    # Use 'sumo' for fast processing. Change to 'sumo-gui' if you want to watch it.
    sumoBinary = "sumo" 
    sumoCmd = [sumoBinary, "-c", "v2v.sumocfg", "--no-step-log", "true", "--random"]
    
    traci.start(sumoCmd)
    
    step = 0
    crash_occurred = False
    
    # We will track the speed of the 10th vehicle
    tracked_vehicle_id = "f1.9" 
    speeds = []
    steps = []
    
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        
        vehicles = traci.vehicle.getIDList()
        
        # --- CRASH INJECTION ---
        # At step 150, force the FIRST vehicle to stop instantly
        if step == 150 and len(vehicles) > 0:
            lead_vehicle = vehicles[0]
            traci.vehicle.setSpeed(lead_vehicle, 0)
            
            # --- FIX: USE setColor INSTEAD OF setHighlight ---
            try:
                traci.vehicle.setColor(lead_vehicle, (255, 0, 0)) # Standard command
            except:
                pass # Ignore if color fails, it's just visual
            
            crash_occurred = True
            print(f"  [!] Crash occurred at step {step}")

        # --- V2V LOGIC (The 'Software' Part) ---
        if scenario_name == "V2V" and crash_occurred:
            for veh_id in vehicles:
                if veh_id != vehicles[0]: 
                    # V2V Logic: Vehicles brake gradually upon receiving the digital alert
                    current_speed = traci.vehicle.getSpeed(veh_id)
                    if current_speed > 0:
                        traci.vehicle.setSpeed(veh_id, current_speed * 0.90) 

        # --- DATA COLLECTION ---
        if tracked_vehicle_id in vehicles:
            speeds.append(traci.vehicle.getSpeed(tracked_vehicle_id))
            steps.append(step)
            
        step += 1
        if step > 400: break 

    traci.close()
    return steps, speeds

# --- 3. RUN BOTH SCENARIOS ---
print("Running Legacy Scenario...")
legacy_steps, legacy_speeds = run_simulation("Legacy")

print("Running V2V Scenario...")
v2v_steps, v2v_speeds = run_simulation("V2V")

# --- 4. PLOT RESULTS ---
plt.style.use('bmh') 
plt.figure(figsize=(10, 6))

plt.plot(legacy_steps, legacy_speeds, label='Legacy (Visual Reaction)', color='red', linestyle='--')
plt.plot(v2v_steps, v2v_speeds, label='V2V (Digital Awareness)', color='green', linewidth=2)

plt.axvline(x=150, color='black', linestyle=':', label='Crash Event (t=150)')
plt.title('Impact of V2V on Traffic Flow Stability')
plt.xlabel('Simulation Step (Time)')
plt.ylabel('Vehicle Speed (m/s)')
plt.legend()
plt.grid(True)

print("Simulation complete. Displaying graph...")
plt.show()