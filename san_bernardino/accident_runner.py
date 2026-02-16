import os
import sys
import optparse
import random
import traci

def check_sumo_home():
    if 'SUMO_HOME' in os.environ:
        tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
        sys.path.append(tools)
    else:
        sys.exit("please declare environment variable 'SUMO_HOME'")

def get_options():
    optParser = optparse.OptionParser()
    optParser.add_option("--nogui", action="store_true",
                         default=False, help="run the commandline version of sumo")
    options, args = optParser.parse_args()
    return options

def run():
    step = 0
    # Accident parameters
    accident_probability = 0.002  # Probability of an accident per step
    accident_duration = 1000      # Duration of the accident in steps

    print("Accident script running...")
    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        
        # Simulate an accident
        if random.random() < accident_probability:
            vehicle_ids = traci.vehicle.getIDList()
            if vehicle_ids:
                victim_id = random.choice(vehicle_ids)
                try:
                    # Make the vehicle stop (simulate breakdown/accident)
                    edge = traci.vehicle.getRoadID(victim_id)
                    pos = traci.vehicle.getLanePosition(victim_id)
                    lane_index = traci.vehicle.getLaneIndex(victim_id)
                    
                    if not edge.startswith(":"): # Avoid accidents in junctions for simplicity
                        # Stop 20m ahead to allow for braking
                        stop_pos = pos + 20
                        # Ensure we don't go beyond the lane length
                        lane_len = traci.lane.getLength(f"{edge}_{lane_index}")
                        if stop_pos < lane_len:
                            traci.vehicle.setStop(victim_id, edge, pos=stop_pos, laneIndex=lane_index, duration=accident_duration)
                            traci.vehicle.setColor(victim_id, (255, 0, 0, 255)) # Turn red
                            print(f"Accident occurred! Vehicle {victim_id} stopped on edge {edge} at step {step}")
                except traci.TraCIException as e:
                    print(f"Failed to cause accident for {victim_id}: {e}")

        step += 1

    traci.close()
    sys.stdout.flush()

if __name__ == "__main__":
    check_sumo_home()
    options = get_options()

    if options.nogui:
        sumoBinary = "sumo"
    else:
        sumoBinary = "sumo-gui"

    # Assume we are running from the parent directory or san_bernardino directory
    # Adjust config path accordingly
    config_file = "san_bernardino/san_bernardino.sumocfg"
    if not os.path.exists(config_file):
        config_file = "san_bernardino.sumocfg" # If running from inside the dir

    sumoCmd = [sumoBinary, "-c", config_file]
    
    traci.start(sumoCmd)
    run()
