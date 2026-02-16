# SUMO Simulation Project

This project contains two SUMO simulations: an isolated traffic light intersection and a realistic traffic simulation of a San Bernardino area using OpenStreetMap data.

## Prerequisites

- **SUMO (Simulation of Urban MObility)**: Ensure SUMO is installed and added to your system path.
- **Python 3**: Required for running the accident simulation script.

## 1. Isolated Intersection

A simple simulation of a single traffic light intersection with 4 approaches.

### How to Run
Run the following command from the project root:




### How to Run (OpenAI/Static Controller)
The controller supports both OpenAI LLM control and Static (Fixed-Time) control for comparison.

**LLM Mode (Default):**
1.  Set your API key:
    ```bash
    export OPENAI_API_KEY="your_api_key_here"
    ```
2.  Run the controller:
    ```bash
    python3 intersection/openai_traffic_control.py --mode llm
    ```

**Static Mode:**
Run without API key:
```bash
python3 intersection/openai_traffic_control.py --mode static
```

## 2. San Bernardino Area

A simulation of a real-world area in San Bernardino, CA, imported from OpenStreetMap. This includes real street names and realistic road geometry.

### How to Run (Standard Traffic)
Run the following command from the project root:

```bash
sumo-gui -c san_bernardino/san_bernardino.sumocfg
```
Once the GUI opens, press the **Play** button to start the simulation. You can zoom in to see street names on the edges.

### How to Run (Accident Simulation)
To simulate random vehicle breakdowns/accidents where vehicles stop and turn red:

Run the Python script:
```bash
python3 san_bernardino/accident_runner.py
```
This script will automatically open the SUMO GUI and control the simulation via TraCI.
- **Note**: Ensure `SUMO_HOME` environment variable is set if you encounter issues, though the script attempts to locate tools automatically.

## Directory Structure

- `intersection/`: Contains files for the isolated intersection.
- `san_bernardino/`: Contains files for the San Bernardino simulation (OSM data, network, routes, config).
