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

def run_single_test(scenario_name, reaction_time):
    # Start SUMO in headless mode (no GUI) for speed
    # We use "--random" to ensure slight variations, but we control the main variables
    sumoCmd = ["sumo", "-c", "v2v.sumocfg", "--no-step-log", "true", "--random"]
    traci.start(sumoCmd)
    
    step = 0
    crash_time = 100
    crash_veh = "f1.0"
    subject_veh = "f1.1" # The car immediately behind the crash
    
    crash_occurred = False
    min_gap = 1000.0 # Start with a huge gap
    
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        vehicles = traci.vehicle.getIDList()
        
        # --- CRASH INJECTION ---
        if step == crash_time and crash_veh in vehicles:
            traci.vehicle.setSpeed(crash_veh, 0)
            traci.vehicle.setColor(crash_veh, (255, 0, 0))
            crash_occurred = True

        # --- APPLY REACTION TIME LOGIC ---
        if crash_occurred and subject_veh in vehicles:
            
            # SCENARIO A: LEGACY
            # Driver sees crash visually -> Waits 'reaction_time' -> Brakes
            if scenario_name == "Legacy":
                # Calculate visual distance (Shockwave delay)
                # In SUMO, we simulate this by delaying the braking command
                # We assume visual recognition happens when gap < 30m
                leader_info = traci.vehicle.getLeader(subject_veh)
                if leader_info and leader_info[1] < 30:
                    # Now apply the human reaction delay
                    # We simulate this by NOT letting them brake fully yet
                    # (This is a simplified behavioral model for the loop)
                    pass 
                
                # We rely on SUMO's 'tau' parameter which we set below

            # SCENARIO B: V2V
            # Driver gets alert instantly -> Waits 'reaction_time' -> Brakes
            if scenario_name == "V2V":
                # The alert arrives at t=100. The driver reacts at t = 100 + reaction_time
                # We FORCE braking after the reaction delay
                reaction_steps = int(reaction_time) # Assuming 1 step = 1 sec approx for simplicity
                if step >= (crash_time + reaction_steps):
                     curr_speed = traci.vehicle.getSpeed(subject_veh)
                     if curr_speed > 0:
                         traci.vehicle.setSpeed(subject_veh, curr_speed * 0.9) # Braking

        # --- MEASURE RESULT ---
        if subject_veh in vehicles:
            # Set the driver's imperfection (tau) dynamically
            traci.vehicle.setTau(subject_veh, reaction_time)
            
            leader = traci.vehicle.getLeader(subject_veh)
            if leader:
                gap = leader[1]
                if gap < min_gap:
                    min_gap = gap
        
        step += 1
        if step > 200: break

    traci.close()
    return min_gap

# --- RUN SENSITIVITY SWEEP ---
# Test reaction times from 0.5 seconds (F1 Driver) to 2.5 seconds (Distracted/Old)
reaction_times = [0.5, 1.0, 1.5, 2.0, 2.5]

legacy_results = []
v2v_results = []

print("Running Sensitivity Analysis (This may take a minute)...")

for rt in reaction_times:
    print(f"  Testing Reaction Time: {rt}s...")
    
    # Run Legacy
    # For Legacy, higher reaction time is fatal because they see it late AND react late
    # We simulate this by letting SUMO's default car-following model handle the 'tau'
    gap_leg = run_single_test("Legacy", rt)
    legacy_results.append(gap_leg)
    
    # Run V2V
    # For V2V, we inject the 'early braking' command in the script
    gap_v2v = run_single_test("V2V", rt)
    v2v_results.append(gap_v2v)

# --- PLOTTING ---
plt.style.use('bmh')
plt.figure(figsize=(10, 6))

plt.plot(reaction_times, legacy_results, 'o--', color='red', linewidth=2, label='Legacy (Visual Warning)')
plt.plot(reaction_times, v2v_results, 's-', color='green', linewidth=2, label='V2V (Digital Warning)')

# Add a "Crash Line"
plt.axhline(y=2.0, color='black', linestyle=':', linewidth=2, label='Crash Threshold (2m)')

# Fill the crash area
plt.fill_between(reaction_times, 0, 2.0, color='red', alpha=0.1)
plt.text(1.5, 1, "CRASH ZONE", color='red', fontweight='bold', ha='center')

plt.title('Impact of Driver Reaction Time on Safety')
plt.xlabel('Driver Reaction Time (seconds)')
plt.ylabel('Minimum Safety Gap (meters)')
plt.legend()
plt.grid(True)

print("Analysis Complete. Graph Generated.")
plt.show()