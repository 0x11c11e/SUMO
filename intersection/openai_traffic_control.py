import os
import sys
import traci
from openai import OpenAI
import time

def check_sumo_home():
    if 'SUMO_HOME' in os.environ:
        tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
        sys.path.append(tools)
    else:
        sys.exit("please declare environment variable 'SUMO_HOME'")

def get_openai_decision(north_queue, south_queue, east_queue, west_queue, current_phase):
    api_key = os.environ.get('OPENAI_API_KEY')
    if not api_key:
        print("OPENAI_API_KEY not found. Using simple logic.")
        return "NS" if (north_queue + south_queue) > (east_queue + west_queue) else "EW"

    try:
        client = OpenAI(api_key=api_key)
        
        prompt = f"""
        You are controlling a traffic light. 
        Traffic queues:
        - North: {north_queue} vehicles
        - South: {south_queue} vehicles
        - East: {east_queue} vehicles
        - West: {west_queue} vehicles
        
        Current Phase: {current_phase} (NS means North-South green, EW means East-West green).
        
        Goal: Minimize waiting time.
        
        Output ONLY one of these two strings: "NS" or "EW".
        """
        response = client.chat.completions.create(
            model="gpt-4o",
            messages=[
                {"role": "system", "content": "You are a traffic control assistant. Output only NS or EW."},
                {"role": "user", "content": prompt}
            ],
            max_tokens=10
        )
        decision = response.choices[0].message.content.strip()
        if decision in ["NS", "EW"]:
            return decision
        return "NS" # Fallback
    except Exception as e:
        print(f"OpenAI API Error: {e}")
        return "NS" # Fallback

import argparse

def get_static_decision(step, interval=30):
    # Simple static logic: switch every 'interval' steps
    # If step is a multiple of interval, switch phase
    # This function returns "SWITCH" if it's time to switch, else None
    if step % interval == 0:
        return "SWITCH"
    return None

def run(mode):
    step = 0
    # Define lane IDs (adjust based on your network)
    # Assuming standard 4-way intersection from previous task
    lanes = {
        "N": "N2C_0",
        "S": "S2C_0",
        "E": "E2C_0",
        "W": "W2C_0"
    }
    
    tls_id = "center" # ID of the traffic light
    
    # Phase definitions (adjust indices based on your net.xml)
    # Phase 0: NS Green, Phase 2: EW Green (usually 0 and 2 are green phases, 1 and 3 are yellow)
    PHASE_NS_GREEN = 0
    PHASE_EW_GREEN = 2
    
    current_phase_name = "NS"

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        
        # Slow down simulation to avoid hitting API rate limits too fast (mostly for LLM mode)
        time.sleep(0.1) 

        # Make a decision every 30 steps (e.g. 30 seconds simulated time)
        if step % 30 == 0:
            n_queue = traci.lane.getLastStepHaltingNumber(lanes["N"])
            s_queue = traci.lane.getLastStepHaltingNumber(lanes["S"])
            e_queue = traci.lane.getLastStepHaltingNumber(lanes["E"])
            w_queue = traci.lane.getLastStepHaltingNumber(lanes["W"])
            
            print(f"Step {step}: Queues - N:{n_queue} S:{s_queue} E:{e_queue} W:{w_queue}")
            
            if mode == "llm":
                decision = get_openai_decision(n_queue, s_queue, e_queue, w_queue, current_phase_name)
                print(f"OpenAI Decision: {decision}")
                
                if decision == "NS":
                    traci.trafficlight.setPhase(tls_id, PHASE_NS_GREEN)
                    current_phase_name = "NS"
                else:
                    traci.trafficlight.setPhase(tls_id, PHASE_EW_GREEN)
                    current_phase_name = "EW"
            
            elif mode == "static":
                # Static logic: Switch phase every 30 steps (which is implicitly handled by this block running every 30 steps)
                # We just toggle
                if current_phase_name == "NS":
                    traci.trafficlight.setPhase(tls_id, PHASE_EW_GREEN)
                    current_phase_name = "EW"
                    print("Static Decision: Switch to EW")
                else:
                    traci.trafficlight.setPhase(tls_id, PHASE_NS_GREEN)
                    current_phase_name = "NS"
                    print("Static Decision: Switch to NS")

        step += 1

    traci.close()
    sys.stdout.flush()

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Traffic Light Controller")
    parser.add_argument("--mode", choices=["llm", "static"], default="llm", help="Control mode: 'llm' (OpenAI) or 'static' (Fixed Time)")
    args = parser.parse_args()

    check_sumo_home()
    
    sumoBinary = "sumo-gui"
    config_file = "intersection/configuration.sumocfg"
    
    # Try to start SUMO and connect
    try:
        sumoCmd = [sumoBinary, "-c", config_file, "--start"]
        traci.start(sumoCmd)
        print(f"Started new SUMO instance in {args.mode} mode.")
        run(args.mode)
    except traci.FatalTraCIError as e:
        print(f"Failed to start SUMO: {e}")
    except traci.TraCIException as e:
        print(f"TraCI Exception: {e}")
