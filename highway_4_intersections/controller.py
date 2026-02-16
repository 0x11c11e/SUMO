#!/usr/bin/env python3
"""
controller.py  (SUMO-native incidents ONLY, LLM = TEXT GENERATION ONLY)

SUMO 4-intersection (J1-J4) experiment:
- Static signal control (fixed-time) always runs.
- Incidents are ONLY SUMO-native collision reports (no proxies, no injected events).
- LLM is used ONLY to generate narrative text (summary/evidence/actions/public message).
  It does NOT decide incident_type/location/severity/confidence.

Key behavior:
- Pull collisions via TraCI (traci.simulation.getCollisions()) if supported/enabled.
- Deduplicate repeated collision objects across steps.
- Maintain an "active incident" TTL window so a collision persists across several heartbeat ticks.
- Optional heartbeat logging every N steps to record "no_incident" entries for analysis.

Run examples:
  source ~/.venvs/sumo/bin/activate
  export OPENAI_API_KEY=...
  python3 controller.py --mode monitor --log-no-incident --llm-interval 30 --min-report-gap 30
  python3 controller.py --mode monitor --nogui --steps 3600
  python3 controller.py --mode static --nogui

Outputs:
  - results_<mode>.json
  - incident_log.jsonl
"""

import os
import sys
import re
import traci
import time
import json
import argparse
from typing import Dict, List, Any, Optional

# -----------------------------
# Configuration
# -----------------------------
JUNCTIONS = ["J1", "J2", "J3", "J4"]

LANES_CONFIG: Dict[str, Dict[str, List[str]]] = {
    "J1": {
        "W": ["W_J1_0", "W_J1_1", "W_J1_2"],
        "E": ["J2_J1_0", "J2_J1_1", "J2_J1_2"],
        "N": ["N1_J1_0", "N1_J1_1"],
        "S": ["S1_J1_0", "S1_J1_1"],
    },
    "J2": {
        "W": ["J1_J2_0", "J1_J2_1", "J1_J2_2"],
        "E": ["J3_J2_0", "J3_J2_1", "J3_J2_2"],
        "N": ["N2_J2_0", "N2_J2_1"],
        "S": ["S2_J2_0", "S2_J2_1"],
    },
    "J3": {
        "W": ["J2_J3_0", "J2_J3_1", "J2_J3_2"],
        "E": ["J4_J3_0", "J4_J3_1", "J4_J3_2"],
        "N": ["N3_J3_0", "N3_J3_1"],
        "S": ["S3_J3_0", "S3_J3_1"],
    },
    "J4": {
        "W": ["J3_J4_0", "J3_J4_1", "J3_J4_2"],
        "E": ["E_J4_0", "E_J4_1", "E_J4_2"],
        "N": ["N4_J4_0", "N4_J4_1"],
        "S": ["S4_J4_0", "S4_J4_1"],
    },
}

# Phase indices (match your SUMO TLS program)
PHASE_HIGHWAY = 0  # East-West green
PHASE_CROSS = 2    # North-South green

# Static timing plan (seconds)
STATIC_HIGHWAY_GREEN = 40
STATIC_CROSS_GREEN = 20
STATIC_CYCLE = STATIC_HIGHWAY_GREEN + STATIC_CROSS_GREEN

# How often we evaluate/apply static decision (seconds)
DECISION_INTERVAL = 5

# Active collision incident time-to-live (steps)
COLLISION_TTL = 90

# Files
INCIDENT_LOG_PATH = "incident_log.jsonl"


# -----------------------------
# Helpers: SUMO environment
# -----------------------------
def check_sumo_home() -> None:
    if "SUMO_HOME" in os.environ:
        tools = os.path.join(os.environ["SUMO_HOME"], "tools")
        if tools not in sys.path:
            sys.path.append(tools)
    else:
        sys.exit("please declare environment variable 'SUMO_HOME'")


# -----------------------------
# Lane management
# -----------------------------
def _lane_exists(lane_id: str) -> bool:
    try:
        _ = traci.lane.getLength(lane_id)
        return True
    except Exception:
        return False


def _filter_existing_lanes(lanes: List[str]) -> List[str]:
    return [l for l in lanes if _lane_exists(l)]


def build_monitored_lanes() -> Dict[str, Dict[str, List[str]]]:
    """
    Used for telemetry context + sanity prints.
    """
    lanes_out: Dict[str, Dict[str, List[str]]] = {j: {"W": [], "E": [], "N": [], "S": []} for j in JUNCTIONS}

    # 1) Validate configured lanes
    for j in JUNCTIONS:
        cfg = LANES_CONFIG.get(j, {})
        for d in ["W", "E", "N", "S"]:
            lanes_out[j][d] = _filter_existing_lanes(cfg.get(d, []))

    # 2) Fallback using TLS controlled lanes (if needed)
    for j in JUNCTIONS:
        missing = any(len(lanes_out[j][d]) == 0 for d in ["W", "E", "N", "S"])
        if not missing:
            continue

        try:
            controlled = list(set(traci.trafficlight.getControlledLanes(j)))
        except Exception:
            controlled = []

        def dir_guess(lane_id: str) -> Optional[str]:
            s = lane_id.upper()
            if re.search(r"(^|[_\-])W", s):
                return "W"
            if re.search(r"(^|[_\-])E", s):
                return "E"
            if re.search(r"(^|[_\-])N", s):
                return "N"
            if re.search(r"(^|[_\-])S", s):
                return "S"
            if re.search(r"(_|-)S\d", s) or re.search(r"(_|-)S\b", s):
                return "S"
            if re.search(r"(_|-)N\d", s) or re.search(r"(_|-)N\b", s):
                return "N"
            return None

        for lane in controlled:
            g = dir_guess(lane)
            if g and len(lanes_out[j][g]) == 0 and _lane_exists(lane):
                lanes_out[j][g].append(lane)

        for d in ["W", "E", "N", "S"]:
            if len(lanes_out[j][d]) == 0 and controlled:
                lanes_out[j][d] = [l for l in controlled if _lane_exists(l)]

    return lanes_out


# -----------------------------
# Telemetry (context only)
# -----------------------------
def safe_mean(values: List[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def get_phase_name(phase_idx: int) -> str:
    if phase_idx == PHASE_HIGHWAY:
        return "HIGHWAY (Green)"
    if phase_idx == PHASE_CROSS:
        return "CROSS (Green)"
    return "YELLOW/RED"


def get_detailed_telemetry(lanes_map: Dict[str, Dict[str, List[str]]]) -> Dict[str, Any]:
    telemetry: Dict[str, Any] = {}
    for j in JUNCTIONS:
        phase_idx = traci.trafficlight.getPhase(j)
        junction_data: Dict[str, Any] = {"current_phase": get_phase_name(phase_idx)}

        for d, lanes in lanes_map[j].items():
            try:
                halting = sum(traci.lane.getLastStepHaltingNumber(l) for l in lanes)
                mean_speeds = [traci.lane.getLastStepMeanSpeed(l) for l in lanes]
                veh_counts = [traci.lane.getLastStepVehicleNumber(l) for l in lanes]
                junction_data[d] = {
                    "queue_length": int(halting),
                    "avg_speed": float(safe_mean(mean_speeds)),
                    "vehicle_count": int(sum(veh_counts)),
                    "lanes": lanes,
                }
            except Exception:
                junction_data[d] = {
                    "queue_length": 0,
                    "avg_speed": 0.0,
                    "vehicle_count": 0,
                    "lanes": lanes,
                    "error": "telemetry_failed",
                }

        telemetry[j] = junction_data
    return telemetry


# -----------------------------
# SUMO-native collisions + dedup
# -----------------------------
def get_sumo_collisions(step: int) -> List[Dict[str, Any]]:
    """
    Pull collisions from SUMO if supported and collision checks are enabled.
    """
    events: List[Dict[str, Any]] = []
    try:
        collisions = traci.simulation.getCollisions()
    except Exception:
        collisions = []

    for c in collisions or []:
        try:
            ev = {
                "type": "accident",
                "step": int(step),
                "sim_time": float(traci.simulation.getTime()),
                "note": f"Collision detected between {c.collider} and {c.victim}",
                "lane_id": str(c.lane),
                "pos": float(c.pos),
                "collision_type": str(c.type),
                "collider": str(c.collider),
                "collider_speed": float(c.colliderSpeed),
                "victim": str(c.victim),
                "victim_speed": float(c.victimSpeed),
            }
            events.append(ev)
        except Exception:
            continue

    return events


def dedup_collision_events(
    events: List[Dict[str, Any]],
    cache: Dict[str, int],
    step: int,
    dedup_window_steps: int,
) -> List[Dict[str, Any]]:
    """
    Deduplicate repeated collision records across nearby steps.
    Key: (collider, victim, lane_id) sorted for symmetry.
    """
    out: List[Dict[str, Any]] = []

    stale = [k for k, last in cache.items() if (step - last) > dedup_window_steps]
    for k in stale:
        cache.pop(k, None)

    for ev in events:
        if ev.get("type") != "accident":
            continue

        a = str(ev.get("collider", ""))
        b = str(ev.get("victim", ""))
        lane = str(ev.get("lane_id", "unknown"))
        pair = tuple(sorted([a, b]))
        key = f"{pair[0]}|{pair[1]}|{lane}"

        last = cache.get(key)
        if last is not None and (step - last) <= dedup_window_steps:
            continue

        cache[key] = step
        out.append(ev)

    return out


# -----------------------------
# Active collision window (TTL)
# -----------------------------
def add_active_collisions(active: List[Dict[str, Any]], new_events: List[Dict[str, Any]], step: int) -> None:
    for ev in new_events:
        ev2 = dict(ev)
        ev2["_active_until_step"] = int(step + COLLISION_TTL)
        active.append(ev2)


def prune_active(active: List[Dict[str, Any]], step: int) -> List[Dict[str, Any]]:
    return [ev for ev in active if int(ev.get("_active_until_step", -1)) >= step]


def active_snapshot(active: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    for ev in active:
        ev2 = dict(ev)
        ev2.pop("_active_until_step", None)
        out.append(ev2)
    return out


# -----------------------------
# LLM narrative generation (TEXT ONLY)
# -----------------------------
_OPENAI_CLIENT = None


def get_openai_client():
    global _OPENAI_CLIENT
    if _OPENAI_CLIENT is not None:
        return _OPENAI_CLIENT
    api_key = os.environ.get("OPENAI_API_KEY")
    if not api_key:
        return None
    from openai import OpenAI
    _OPENAI_CLIENT = OpenAI(api_key=api_key)
    return _OPENAI_CLIENT


NARRATIVE_SCHEMA: Dict[str, Any] = {
    "name": "incident_narrative",
    "schema": {
        "type": "object",
        "additionalProperties": False,
        "properties": {
            "summary": {"type": "string"},
            "evidence": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 8},
            "recommended_actions": {"type": "array", "items": {"type": "string"}, "minItems": 1, "maxItems": 5},
            "public_message": {"type": "string"},
        },
        "required": ["summary", "evidence", "recommended_actions", "public_message"],
    },
}


def build_narrative_prompt(step: int, collisions_active: List[Dict[str, Any]], telemetry: Dict[str, Any]) -> str:
    return f"""
You are a TSMO dispatcher assistant. ONLY generate text. Do NOT decide incident type.

Inputs:
- COLLISIONS (may be empty): confirmed SUMO collision reports in an active window.
- TELEMETRY: context only.

Rules:
- If COLLISIONS is empty: write a brief all-clear status.
- If COLLISIONS is non-empty: write a brief factual incident narrative.
- Evidence must include lane_id, collision_type, collider/victim IDs, and speeds (m/s) if available.
- Recommended actions should be practical TMC steps.
- Public message should be 1–2 sentences for traveler info systems.

STEP: {step}

COLLISIONS:
{json.dumps(collisions_active, indent=2)}

TELEMETRY:
{json.dumps(telemetry, indent=2)}
""".strip()


def extract_first_json_object(text: str) -> str:
    t = text.strip()
    if t.startswith("```"):
        t = re.sub(r"^```(?:json)?\s*", "", t, flags=re.IGNORECASE)
        t = re.sub(r"\s*```$", "", t)
    start = t.find("{")
    end = t.rfind("}")
    if start != -1 and end != -1 and end > start:
        return t[start:end + 1]
    return t


def llm_generate_narrative(
    telemetry: Dict[str, Any],
    step: int,
    collisions_active: List[Dict[str, Any]],
    model: str = "gpt-4o"
) -> Dict[str, Any]:
    client = get_openai_client()

    # Fallback without LLM
    if client is None:
        if collisions_active:
            c = collisions_active[0]
            lane = str(c.get("lane_id", "unknown"))
            return {
                "summary": f"A collision was reported near {lane}.",
                "evidence": [
                    f"lane_id={lane}",
                    f"collision_type={c.get('collision_type')}",
                    f"collider={c.get('collider')} speed={c.get('collider_speed')} m/s",
                    f"victim={c.get('victim')} speed={c.get('victim_speed')} m/s",
                ],
                "recommended_actions": ["Dispatch responders", "Issue traveler alert", "Monitor for secondary impacts"],
                "public_message": "An incident has been reported. Expect possible delays and use caution.",
            }
        return {
            "summary": "No collisions reported in the active window. Traffic operations appear normal.",
            "evidence": ["No collisions in active window."],
            "recommended_actions": ["Continue monitoring"],
            "public_message": "Traffic is operating normally at this time.",
        }

    prompt = build_narrative_prompt(step, collisions_active, telemetry)

    try:
        resp = client.chat.completions.create(
            model=model,
            messages=[
                {"role": "system", "content": "Return ONLY JSON matching the schema."},
                {"role": "user", "content": prompt},
            ],
            response_format={"type": "json_schema", "json_schema": {**NARRATIVE_SCHEMA, "strict": True}},
            max_tokens=450,
        )
        raw = (resp.choices[0].message.content or "").strip()
        narrative = json.loads(raw)
        narrative["_raw"] = raw
        narrative["_schema_mode"] = "json_schema"
        narrative["_llm_io"] = {
            "prompt": prompt,
            "response": raw,
            "model": model
        }
        return narrative

    except KeyboardInterrupt:
        return {
            "summary": "Narrative generation interrupted by user.",
            "evidence": ["Interrupted (Ctrl+C)"],
            "recommended_actions": ["Continue monitoring"],
            "public_message": "Traffic update temporarily unavailable.",
        }
    except Exception as e:
        # Fallback parsing attempt
        try:
            resp = client.chat.completions.create(
                model=model,
                messages=[
                    {"role": "system", "content": "Return ONLY raw JSON. No markdown. No code fences."},
                    {"role": "user", "content": prompt},
                ],
                max_tokens=450,
            )
            raw = (resp.choices[0].message.content or "").strip()
            clean = extract_first_json_object(raw)
            narrative = json.loads(clean)
            narrative["_raw"] = raw
            narrative["_schema_mode"] = "fallback_parse"
            narrative["_error"] = str(e)
            narrative["_llm_io"] = {
                "prompt": prompt,
                "response": raw,
                "model": model
            }
            return narrative
        except Exception as e2:
            return {
                "summary": "Narrative generation failed due to an API/parse error.",
                "evidence": [f"LLM error: {e2}"],
                "recommended_actions": ["Continue monitoring", "Retry narrative generation later"],
                "public_message": "Traffic update temporarily unavailable.",
                "_llm_io": {
                    "prompt": prompt,
                    "response": f"ERROR: {e2}",
                    "model": model
                }
            }


# -----------------------------
# Logging helpers
# -----------------------------
def append_jsonl(path: str, obj: Dict[str, Any]) -> None:
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(obj) + "\n")
        f.flush()


# -----------------------------
# Control: static plan (always used)
# -----------------------------
def static_decisions(step: int) -> Dict[str, str]:
    cycle_pos = step % STATIC_CYCLE
    decision = "HIGHWAY" if cycle_pos < STATIC_HIGHWAY_GREEN else "CROSS"
    return {j: decision for j in JUNCTIONS}


def apply_decisions(decisions: Dict[str, str], current_phases: Dict[str, str]) -> None:
    for j, decision in decisions.items():
        target_phase = PHASE_HIGHWAY if decision == "HIGHWAY" else PHASE_CROSS
        if decision != current_phases[j]:
            traci.trafficlight.setPhase(j, target_phase)
            current_phases[j] = decision
            print(f"Controller: Switched {j} to {decision}")


# -----------------------------
# Main simulation loop
# -----------------------------
def run(
    mode: str,
    lanes_map: Dict[str, Dict[str, List[str]]],
    max_steps: int,
    llm_model: str,
    llm_interval_steps: int,
    min_report_gap_steps: int,
    log_no_incident: bool,
    collision_dedup_window_steps: int,
) -> None:
    step = 0
    current_phases = {j: "HIGHWAY" for j in JUNCTIONS}
    for j in JUNCTIONS:
        traci.trafficlight.setPhase(j, PHASE_HIGHWAY)

    last_report_step = -10**9
    total_waiting_time = 0.0
    collision_cache: Dict[str, int] = {}

    # Active collisions window
    active_collisions: List[Dict[str, Any]] = []

    if mode == "monitor":
        try:
            os.remove(INCIDENT_LOG_PATH)
        except FileNotFoundError:
            pass

    print("\nMonitored lanes (final):")
    for j in JUNCTIONS:
        print(f"  {j}:")
        for d, llist in lanes_map[j].items():
            print(f"    {d}: {llist}")

    try:
        while traci.simulation.getMinExpectedNumber() > 0 and step < max_steps:
            traci.simulationStep()

            # Static plan always
            if step % DECISION_INTERVAL == 0:
                decisions = static_decisions(step)
                apply_decisions(decisions, current_phases)

            # Pull SUMO-native collisions (this step), dedup them
            collisions_now = get_sumo_collisions(step)
            collisions_now = dedup_collision_events(
                collisions_now,
                cache=collision_cache,
                step=step,
                dedup_window_steps=collision_dedup_window_steps,
            )

            if collisions_now:
                for ev in collisions_now:
                    print(
                        f"EVENT: Accident! {ev.get('collider')} ({ev.get('collider_speed'):.2f}m/s) hit "
                        f"{ev.get('victim')} ({ev.get('victim_speed'):.2f}m/s) on {ev.get('lane_id')} "
                        f"pos {ev.get('pos'):.2f} type={ev.get('collision_type')}"
                    )

            # Update active collision window
            active_collisions = prune_active(active_collisions, step)
            add_active_collisions(active_collisions, collisions_now, step)
            active_collisions_snapshot = active_snapshot(active_collisions)

            if mode == "monitor":
                telemetry = get_detailed_telemetry(lanes_map)

                heartbeat = (llm_interval_steps > 0) and (step % llm_interval_steps == 0)
                should_log = bool(active_collisions_snapshot) or (heartbeat and log_no_incident)

                if should_log and (step - last_report_step) >= min_report_gap_steps:
                    # Deterministic truth (NO LLM decisions)
                    is_accident = bool(active_collisions_snapshot)
                    incident_type = "accident" if is_accident else "no_incident"
                    location = "corridor-wide"
                    severity = 1
                    confidence = 1.0  # SUMO collisions are ground truth

                    if is_accident:
                        c0 = active_collisions_snapshot[0]
                        location = str(c0.get("lane_id", "unknown"))
                        col_type = str(c0.get("collision_type", "")).lower()
                        severity = 4 if "crossing" in col_type else 3

                    # LLM generates narrative only
                    narrative = llm_generate_narrative(telemetry, step, active_collisions_snapshot, model=llm_model)

                    ticket = {
                        "incident_type": incident_type,
                        "location": location,
                        "severity": severity,
                        "confidence": confidence,
                        "evidence": narrative.get("evidence", ["No evidence provided."]),
                        "recommended_actions": narrative.get("recommended_actions", ["Continue monitoring"]),
                        "summary": narrative.get("summary", ""),
                        "public_message": narrative.get("public_message", ""),
                        "_narrative_meta": {
                            "schema_mode": narrative.get("_schema_mode", "none"),
                        },
                    }

                    # Skip logging quiet no-incident entries if user didn't ask for them
                    if (incident_type == "no_incident") and (not log_no_incident) and (not active_collisions_snapshot):
                        pass
                    else:
                        print(f"\n[DISPATCH TICKET - Step {step}]")
                        print("-" * 20)
                        print(json.dumps({k: ticket.get(k) for k in [
                            "incident_type", "location", "severity", "confidence",
                            "evidence", "recommended_actions", "summary", "public_message"
                        ]}, indent=2))
                        print("-" * 20)

                        append_jsonl(INCIDENT_LOG_PATH, {
                            "step": step,
                            "sim_time": float(traci.simulation.getTime()),
                            "ground_truth_events": active_collisions_snapshot,  # collisions only
                            "telemetry": telemetry,
                            "ticket": ticket,
                        })

                    last_report_step = step

                    # Log full I/O for research debug
                    llm_io = narrative.get("_llm_io")
                    if llm_io:
                        log_entry = {
                            "step": step,
                            "prompt": llm_io.get("prompt"),
                            "response": llm_io.get("response"),
                            "model": llm_io.get("model")
                        }
                        append_jsonl("llm_debug_io.jsonl", log_entry)

                time.sleep(0.01)

            # Waiting time metric
            try:
                waiting_time = sum(traci.vehicle.getWaitingTime(veh) for veh in traci.vehicle.getIDList())
            except Exception:
                waiting_time = 0.0
            total_waiting_time += float(waiting_time)

            step += 1

    except KeyboardInterrupt:
        print("\nInterrupt signal received, exiting gracefully...")

    finally:
        try:
            traci.close()
        except Exception:
            pass
        sys.stdout.flush()

    print(f"Simulation Ended. Total Accumulated Waiting Time: {total_waiting_time:.2f}")

    results = {"mode": mode, "total_waiting_time": total_waiting_time, "steps": step}
    with open(f"results_{mode}.json", "w", encoding="utf-8") as f:
        json.dump(results, f, indent=4)


# -----------------------------
# Entrypoint
# -----------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["static", "monitor"], required=True)
    parser.add_argument("--steps", type=int, default=3600, help="Number of steps to run")
    parser.add_argument("--nogui", action="store_true", help="Run without GUI")
    parser.add_argument("--model", type=str, default="gpt-4o", help="OpenAI model for narrative generation")
    parser.add_argument("--seed", type=int, default=42, help="Random seed (unused; kept for compatibility)")
    parser.add_argument("--config", type=str, default="configuration.sumocfg", help="SUMO config file")

    # Research knobs
    parser.add_argument("--llm-interval", type=int, default=30, help="Heartbeat log interval (steps)")
    parser.add_argument("--min-report-gap", type=int, default=30, help="Minimum step gap between logged tickets")
    parser.add_argument("--log-no-incident", action="store_true", help="Log heartbeat 'no_incident' entries too")
    parser.add_argument("--collision-dedup-window", type=int, default=30, help="Deduplicate repeated collisions within N steps")

    args = parser.parse_args()

    check_sumo_home()
    sumoBinary = "sumo" if args.nogui else "sumo-gui"

    try:
        # Enable collision checking/reporting (SUMO-native incidents)
        traci.start([
            sumoBinary,
            "-c", args.config,
            "--start",
            "--quit-on-end",
            "--collision.action", "warn",
            "--collision.check-junctions", "true",
        ])

        lanes_map = build_monitored_lanes()

        run(
            mode=args.mode,
            lanes_map=lanes_map,
            max_steps=args.steps,
            llm_model=args.model,
            llm_interval_steps=args.llm_interval,
            min_report_gap_steps=args.min_report_gap,
            log_no_incident=args.log_no_incident,
            collision_dedup_window_steps=args.collision_dedup_window,
        )

    except KeyboardInterrupt:
        print("\nInterrupted before simulation start completed.")
        try:
            traci.close()
        except Exception:
            pass

    except Exception as e:
        print(f"Error: {e}")
        try:
            traci.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
