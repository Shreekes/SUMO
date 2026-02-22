import os
import sys
import traci
import matplotlib.pyplot as plt

# --- 1. SETUP SUMO PATH ---
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("Error: Please set 'SUMO_HOME' environment variable.")

def run_rescue_sim(scenario_name):
    print(f"Starting {scenario_name} Rescue Simulation...")
    
    # GUI mode enabled
    sumoCmd = ["sumo-gui", "-c", "v2v.sumocfg", "--no-step-log", "true", "--random"]
    traci.start(sumoCmd)
    
    step = 0
    crash_time = 50
    crash_pos = 1800  
    
    # IDs
    crash_veh_id = "f1.0"   
    witness_veh_id = "f1.5" 
    ambulance_id = "f1.15"  
    
    ambulance_dispatched = False
    ambulance_parked = False
    dispatch_time = 0
    arrival_time = None
    
    amb_dist_log = []
    time_log = []

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        vehicles = traci.vehicle.getIDList()

        # --- SETUP: PARK AMBULANCE & COLOR ACTORS ---
        if ambulance_id in vehicles:
            try:
                if not ambulance_dispatched and not ambulance_parked:
                    traci.vehicle.setColor(ambulance_id, (255, 255, 255)) # White
                    traci.vehicle.setLength(ambulance_id, 7.0)
                    traci.vehicle.setSpeed(ambulance_id, 0) # Park it
                    ambulance_parked = True
            except: pass

        if crash_veh_id in vehicles:
            try: traci.vehicle.setColor(crash_veh_id, (255, 0, 0)) # Red
            except: pass
            
        if witness_veh_id in vehicles:
            try: traci.vehicle.setColor(witness_veh_id, (0, 0, 255)) # Blue
            except: pass

        # --- 1. THE CRASH ---
        if step == crash_time and crash_veh_id in vehicles:
            traci.vehicle.setSpeed(crash_veh_id, 0)
            crash_pos = traci.vehicle.getPosition(crash_veh_id)[0]
            print(f"  [!] CRASH in Lane 0 at {crash_pos:.1f}m")

        # --- 2. DISPATCH LOGIC ---
        
        # Scenario A: Legacy (Witness passes by -> Calls 911)
        if scenario_name == "Legacy":
            if not ambulance_dispatched and crash_veh_id in vehicles and witness_veh_id in vehicles:
                witness_pos = traci.vehicle.getPosition(witness_veh_id)[0]
                dist_to_crash = crash_pos - witness_pos
                
                # FIX: Detection Range increased to 60m
                # Trigger even if they are changing lanes or passing by
                if 0 < dist_to_crash < 60: 
                    print(f"  [Legacy] Witness passing crash (dist={dist_to_crash:.1f}m). Calling 911!")
                    ambulance_dispatched = True
                    dispatch_time = step
                    
                    # Dispatch Ambulance (Lane 1 Bypass)
                    traci.vehicle.setSpeed(ambulance_id, -1) 
                    traci.vehicle.changeLane(ambulance_id, 1, 10000) 

        # Scenario B: V2V (Instant Alert)
        if scenario_name == "V2V":
            # Instant dispatch (+2s delay)
            if step == (crash_time + 2) and not ambulance_dispatched:
                print(f"  [V2V] Alert Received at t={step}. Dispatching!")
                ambulance_dispatched = True
                dispatch_time = step
                
                # Dispatch Ambulance (Lane 1 Bypass)
                traci.vehicle.setSpeed(ambulance_id, -1)
                traci.vehicle.changeLane(ambulance_id, 1, 10000)


        # --- DATA LOGGING ---
        if ambulance_id in vehicles:
            amb_pos = traci.vehicle.getPosition(ambulance_id)[0]
            remaining_dist = max(0, crash_pos - amb_pos)
            
            amb_dist_log.append(remaining_dist)
            time_log.append(step)
            
            # Arrival Check (within 15m)
            if remaining_dist < 15 and arrival_time is None:
                arrival_time = step
                print(f"  [{scenario_name}] Ambulance Arrived at t={step}")
            
        step += 1
        if step > 1200: break

    traci.close()
    return time_log, amb_dist_log, dispatch_time, arrival_time

# --- RUN SIMULATIONS ---
print("--- RUNNING LEGACY ---")
leg_t, leg_d, leg_start, leg_end = run_rescue_sim("Legacy")

print("--- RUNNING V2V ---")
v2v_t, v2v_d, v2v_start, v2v_end = run_rescue_sim("V2V")

# --- PLOTTING ---
plt.style.use('bmh')
plt.figure(figsize=(10, 6))

plt.plot(leg_t, leg_d, color='red', linewidth=3, label='Legacy (Delayed Dispatch)')
plt.plot(v2v_t, v2v_d, color='green', linewidth=3, label='V2V (Instant Dispatch)')

# Markers
if leg_end:
    plt.plot(leg_end, 0, '*', color='red', markersize=15, label=f'Legacy Arrival (t={leg_end})')
if v2v_end:
    plt.plot(v2v_end, 0, '*', color='green', markersize=15, label=f'V2V Arrival (t={v2v_end})')

plt.title('Emergency Rescue Time: 2-Lane Bypass Scenario')
plt.xlabel('Time (Simulation Steps)')
plt.ylabel('Distance to Crash Site (m)')
plt.legend()
plt.grid(True)
plt.gca().invert_yaxis() 

plt.show()